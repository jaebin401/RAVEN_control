#include "raven_control/runtime/startup.hpp"

#include "raven_control/runtime/instance_lock.hpp"
#include "raven_control/runtime/status_view.hpp"

#include <array>
#include <cerrno>
#include <fcntl.h>
#include <sstream>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <ctime>
#include <unistd.h>

namespace raven_control::runtime {

using input::KeyboardInput;
using input::OperatorEvent;
using namespace std::chrono_literals;

TerminalOutput::TerminalOutput(int input_fd)
{
    std::array<char, 1024> name{};
    const int error = ::ttyname_r(input_fd, name.data(), name.size());
    if (error != 0)
        throw std::system_error(error, std::generic_category(), "Cannot find terminal output");
    fd_ = ::open(name.data(), O_WRONLY | O_CLOEXEC | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0)
        throw std::system_error(errno, std::generic_category(), "Cannot open terminal output");
}

TerminalOutput::~TerminalOutput()
{
    (void)::close(fd_);
}

bool TerminalOutput::write(
    std::string_view text, std::chrono::milliseconds budget) const noexcept
{
    const auto deadline = Clock::now() + budget;
    bool first_attempt = true;
    while (!text.empty() && (first_attempt || Clock::now() < deadline)) {
        first_attempt = false;
        const auto written = ::write(fd_, text.data(), text.size());
        if (written > 0) {
            text.remove_prefix(static_cast<std::size_t>(written));
            continue;
        }
        if ((errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) ||
            Clock::now() >= deadline) {
            return false;
        }
        std::this_thread::sleep_for(2ms);
    }
    return text.empty();
}

namespace {

static_assert(std::atomic<int>::is_always_lock_free,
              "Signal handlers need lock-free atomic flags");
std::atomic<int> startup_exit{0};
std::atomic<int> signal_fd{-1};
std::atomic<int> hangup_seen{0};
struct SignalRecord {
    int kind;
    timespec time;
};

void notifySignal(int kind) noexcept
{
    const int error = errno;
    startup_exit = 1;
    if (kind == SIGHUP)
        hangup_seen = 1; // HUP must survive a full nonblocking signal pipe.
    SignalRecord record{kind, {}};
    (void)::clock_gettime(CLOCK_MONOTONIC, &record.time);
    const auto fd = signal_fd.load(std::memory_order_relaxed);
    if (fd >= 0)
        (void)::write(fd, &record, sizeof(record));
    errno = error;
}

}  // namespace

RuntimeSignals::RuntimeSignals()
{
    int fds[2]{};
    if (::pipe(fds) < 0)
        throw std::system_error(errno, std::generic_category(), "Cannot create signal pipe");
    read_fd_ = fds[0];
    write_fd_ = fds[1];
    try {
        for (int fd : fds) {
            if (::fcntl(fd,F_SETFL,O_NONBLOCK) < 0 || ::fcntl(fd,F_SETFD,FD_CLOEXEC) < 0)
                throw std::system_error(errno, std::generic_category(), "Cannot configure signal pipe");
        }
        signal_fd = write_fd_;
        struct sigaction action{};
        sigemptyset(&action.sa_mask);
        action.sa_handler = notifySignal;
        for (int kind : {SIGINT, SIGTERM, SIGHUP, SIGQUIT})
            if (::sigaction(kind, &action, nullptr) < 0)
                throw std::system_error(errno, std::generic_category(), "Cannot install signal handler");
        action.sa_handler = SIG_IGN;
        for (int kind : {SIGTSTP, SIGTTIN, SIGTTOU})
            if (::sigaction(kind, &action, nullptr) < 0)
                throw std::system_error(errno, std::generic_category(), "Cannot protect terminal job");
    } catch (...) {
        signal_fd = -1;
        ::close(read_fd_);
        ::close(write_fd_);
        throw;
    }
}

RuntimeSignals::~RuntimeSignals()
{
    signal_fd = -1;
    ::close(read_fd_);
    ::close(write_fd_);
}

const std::atomic<int>& RuntimeSignals::startupExit() const noexcept
{
    return startup_exit;
}

ExitSignals RuntimeSignals::poll(Clock::time_point now) const noexcept
{
    ExitSignals result;
    result.hangup = hangup_seen != 0;
    SignalRecord record{};
    for (unsigned i=0; i<32 && ::read(read_fd_, &record, sizeof(record)) == sizeof(record); ++i) {
        if (record.kind == SIGTERM) {
            timespec stamp{};
            if (::clock_gettime(CLOCK_MONOTONIC,&stamp) == 0 && record.time.tv_sec != 0) {
                const auto delta = std::chrono::seconds(stamp.tv_sec-record.time.tv_sec) +
                    std::chrono::nanoseconds(stamp.tv_nsec-record.time.tv_nsec);
                result.term = now - std::chrono::duration_cast<Clock::duration>(delta);
            } else {
                result.quit = true;
            }
        } else if (record.kind != SIGHUP) {
            result.quit = true;
        }
    }
    return result;
}

void requireForegroundTerminal(int input_fd)
{
    if (::isatty(input_fd) != 1)
        throw std::invalid_argument("터미널 입력이 필요합니다.");
    if (::tcgetpgrp(input_fd) != ::getpgrp())
        throw std::invalid_argument("포그라운드 터미널에서 실행하세요.");
}

Options parseOptions(int argc, char** argv)
{
    if (argc > 5)
        throw std::invalid_argument("Usage: raven_main [CAN device] [joint limits YAML] [motor YAML] [main YAML]");
    Options options;
    if (argc > 1) options.device = argv[1];
    if (argc > 2) options.limits = argv[2];
    if (argc > 3) options.motors = argv[3];
    if (argc > 4) options.main_config = argv[4];
    if (!validCanDeviceName(options.device))
        throw std::invalid_argument("Invalid CAN device name");
    return options;
}

std::string startupNotice(const Options& options,
                          const raven_control::config::MotorRuntimeConfig& config,
                          const raven_control::safety::JointLimiterMap& limits)
{
    std::ostringstream out;
    out << "\x1b[?2004hRAVEN OFF 준비 · 전원 상태 미확인 · CAN " << options.device
        << "\n관절 한계: " << options.limits
        << "\n모터 설정: " << options.motors
        << "\n제어 주기: " << config.control_period.count() << " ms\n";
    for (const auto* name : joint_names) {
        const auto& limit = limits.at(name);
        out << name << " · 하드 한계 ["
            << limit.config().hard_min_rad / radians_per_degree << "°, "
            << limit.config().hard_max_rad / radians_per_degree << "°]"
            << " · 소프트 한계 [" << limit.softMinRad() / radians_per_degree
            << "°, " << limit.softMaxRad() / radians_per_degree << "°]"
            << " · 0° 여유 " << zeroPoseMarginRad(limit) / radians_per_degree << "°";
        if (!zeroPoseMarginOk(limit))
            out << " · 경고: 2° 미만";
        out << '\n';
    }
    out << emergency_notice << '\n'
        << "SIGSTOP·SIGKILL은 막을 수 없습니다.\n"
        << "첫 명령은 세 모터 정지입니다. 지금 팔에 힘이 들어가 있다면 떨어질 수 있습니다.\n"
        << "팔이 받침대 위에 있는지, 다른 RAVEN 제어 프로그램이 꺼져 있는지, "
        << "E-Stop이 손에 닿는지 확인하세요.\n"
        << "확인 후 Y를 새로 누르세요. Q는 취소합니다.\n";
    return out.str();
}

bool waitForStartup(KeyboardInput& keyboard, const std::atomic<int>& exit_signal)
{
    // Already buffered keys must not acknowledge the newly displayed warning.
    const auto before_confirmation = keyboard.poll(Clock::now());
    if (before_confirmation.input_ended)
        return false;

    while (!exit_signal) {
        const auto events = keyboard.poll(Clock::now());
        if (events.input_ended)
            return false;
        if (events.stop)
            continue;
        bool accepted = false;
        for (auto event : events.commands) {
            if (event == OperatorEvent::Quit)
                return false;
            accepted |= event == OperatorEvent::Confirm;
        }
        if (accepted)
            return !exit_signal;
        std::this_thread::sleep_for(5ms);
    }
    return false;
}

}  // namespace raven_control::runtime
