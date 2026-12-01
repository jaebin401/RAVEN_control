#include "raven_control/logging/control_log.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <fcntl.h>
#include <filesystem>
#include <system_error>
#include <thread>
#include <unistd.h>

namespace raven_control::logging {
namespace {

long long micros(runtime::Clock::duration time)
{
    return std::chrono::duration_cast<std::chrono::microseconds>(time).count();
}

bool writeSample(std::FILE* file, const ControlSample& record)
{
    if (std::fprintf(file,  "%lld,%u,\"%s\",%.7f,%lld,%d,%d",
                     micros(record.time.time_since_epoch()), static_cast<unsigned>(record.phase), record.reason,
                     record.alpha, micros(record.delay), record.stopped, record.fault) < 0)
        return false;
    for (std::size_t i = 0; i < record.feedback.size(); ++i) {
        const auto& f = record.feedback[i];
        const auto& cmd = record.requested[i];
        if (std::fprintf(file, ",%lld,%lld,%.7f,%.7f,%.7f,%.5f,%.5f,%.7f,%.7f,%.7f,%.7f,%.7f,%d",
            micros(f.received_at.time_since_epoch()), f.valid ? micros(record.time-f.received_at) : -1LL,
            f.position_rad, f.velocity_rad_s, f.torque_nm, f.temperature_celsius,
            f.bus_voltage_v, cmd.torque_nm, record.transmitted[i], cmd.kd_nm_s_rad,
            record.transmitted_kd[i], cmd.wall_depth_rad, record.sent[i]) < 0)
            return false;
    }
    if(std::fprintf(file,",%u,%zu,%d,%d,%.7f,%.7f,%u,%d",record.position_step,record.segment,record.pending,
        record.position_locked,record.brake_rate,record.certified_clearance_m,record.position_source,record.path_certified)<0)return false;
    for(std::size_t i=0;i<3;++i) {
        const auto& want=record.position_requested[i];const auto& actual=record.position_sent[i];
        if(std::fprintf(file,",%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%.7f,%d",
            want.q_rad,want.speed_rad_s,want.kp_nm_rad,want.kd_nm_s_rad,want.feedforward_nm,
            actual.q_rad,actual.speed_rad_s,actual.kp_nm_rad,actual.kd_nm_s_rad,actual.feedforward_nm,
            record.position_error[i],record.drive_base[i],record.drive_total[i],record.speed_limited[i])<0)return false;
    }
    return std::fputc('\n', file) != EOF && std::fflush(file) == 0;
}

}  // namespace

struct ControlLog::Shared {
    static constexpr std::size_t capacity = 1024;
    std::array<ControlSample, capacity> data{};
    std::atomic<std::size_t> read{0};
    std::atomic<std::size_t> write{0};
    std::atomic<bool> done{false};
    std::atomic<bool> failed{false};
    std::atomic<std::uint64_t> dropped{0};
    std::FILE* file = nullptr;
    ~Shared() { if (file) std::fclose(file); }
};

ControlLog::ControlLog(const std::string& directory) : shared_(std::make_shared<Shared>())
{
    std::filesystem::create_directories(directory);
    auto pattern = (std::filesystem::path(directory) / "raven_float_XXXXXX").string();
    const int fd = ::mkstemp(pattern.data());
    if (fd < 0)
        throw std::system_error(errno, std::generic_category(), "Cannot open FLOAT log");
    shared_->file = ::fdopen(fd, "w");
    if (!shared_->file) {
        ::close(fd);
        throw std::system_error(errno, std::generic_category(), "Cannot start FLOAT log");
    }
    const auto file = shared_->file;
    if (std::fprintf(file, "command_us,state,reason,alpha,loop_us,stop_confirmed,fault") < 0)
        throw std::runtime_error("Cannot write FLOAT log header");
    for (unsigned i = 0; i < 3; ++i) {
        for (const auto* label : {"feedback_us", "age_us", "q_rad", "v_rad_s",
                "feedback_nm", "temp_c", "bus_v", "requested_nm", "sent_nm",
                "requested_kd_nm_s_rad", "sent_kd_nm_s_rad", "wall_depth_rad", "sent"})
            if (std::fprintf(file, ",j%u_%s", i, label) < 0)
                throw std::runtime_error("Cannot write FLOAT log header");
    }
    if(std::fprintf(file,",position_step,position_segment,position_pending,position_locked,brake_rate,certified_clearance_m,position_source,path_certified")<0)
        throw std::runtime_error("Cannot write POSITION log header");
    for(unsigned i=0;i<3;++i)for(const auto* label:{"requested_qd","requested_wd","requested_kp","requested_kd","requested_ff",
        "sent_qd","sent_wd","sent_kp","sent_kd","sent_ff","error","drive_base","drive_total","speed_limited"})
        if(std::fprintf(file,",p_j%u_%s",i,label)<0)throw std::runtime_error("Cannot write POSITION log header");
    if (std::fputc('\n', file) == EOF || std::fflush(file) != 0)
        throw std::runtime_error("Cannot flush FLOAT log header");
    start([file](const auto& record){ return writeSample(file,record); });
}

ControlLog::ControlLog(Sink sink) : shared_(std::make_shared<Shared>())
{
    if (!sink)
        throw std::invalid_argument("Missing control log sink");
    start(std::move(sink));
}

void ControlLog::start(Sink sink)
{
    using namespace std::chrono_literals;
    std::thread([s = shared_, sink = std::move(sink)]{
        for (;;) {
            const auto index = s->read.load(std::memory_order_relaxed);
            if (index == s->write.load(std::memory_order_acquire)) {
                if (s->done.load())
                    return;
                std::this_thread::sleep_for(5ms);
                continue;
            }
            try {
                if (!sink(s->data[index])) {
                    s->failed.store(true);
                    return;
                }
            } catch (...) {
                s->failed.store(true);
                return;
            }
            s->read.store((index + 1) % Shared::capacity, std::memory_order_release);
        }
    }).detach();
}

ControlLog::~ControlLog()
{
    shared_->done.store(true);
}

void ControlLog::push(const ControlSample& record) noexcept
{
    auto& s = *shared_;
    const auto index = s.write.load(std::memory_order_relaxed);
    const auto next = (index + 1) % Shared::capacity;
    if (s.done.load() || s.failed.load() || next == s.read.load(std::memory_order_acquire)) {
        ++s.dropped;
        return;
    }
    s.data[index] = record;
    s.write.store(next, std::memory_order_release);
}

std::uint64_t ControlLog::finish() noexcept
{
    using namespace std::chrono_literals;
    auto& s = *shared_;
    const auto deadline = runtime::Clock::now()+100ms;
    const auto end = s.write.load(std::memory_order_acquire);
    s.done.store(true);
    auto first_pending = s.read.load(std::memory_order_acquire);
    while (first_pending != end && !s.failed.load() && runtime::Clock::now() < deadline) {
        std::this_thread::sleep_until(std::min(deadline, runtime::Clock::now()+1ms));
        first_pending = s.read.load(std::memory_order_acquire);
    }
    return s.dropped.load() + (end+Shared::capacity-first_pending)%Shared::capacity;
}

bool ControlLog::healthy() const noexcept { return !shared_->failed.load(); }
std::uint64_t ControlLog::lost() const noexcept { return shared_->dropped.load(); }

}  // namespace raven_control::logging
