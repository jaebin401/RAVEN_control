#include "raven_control/config/motor_config.hpp"
#include "raven_control/input/keyboard_input.hpp"
#include "raven_control/runtime/instance_lock.hpp"
#include "raven_control/runtime/motor_session.hpp"
#include "raven_control/runtime/startup.hpp"
#include "raven_control/runtime/status_view.hpp"

#include <cerrno>
#include <csignal>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>
#include <unistd.h>

namespace {

using raven_control::input::KeyboardInput;
using namespace raven_control::runtime;
using namespace std::chrono_literals;

int finish(StatusView& view, KeyboardInput& keyboard, TerminalOutput& output,
           int code, std::string_view notice) noexcept
{
    const auto deadline = Clock::now() + 100ms;
    // Do not let a late screen clear overwrite the last safety notice.
    const bool screen_stopped = view.stopUntil(deadline);
    keyboard.restore();
    if (screen_stopped) {
        (void)output.write("\x1b[?2004l");
        const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
            deadline - Clock::now());
        if (remaining > 0ms)
            (void)output.write(notice, remaining);
    }
    return code;
}

int runController(MotorSession& motors, raven_control::logging::ControlLog* log,
                  KeyboardInput& keyboard, std::shared_ptr<TerminalOutput> output,
                  const Options& options, Clock::duration control_period,
                  const RuntimeSignals& signals)
{
    auto& modes = motors.modes();
    StatusView view([output](std::string_view message) {
        return output->write(message, 30ms);
    });
    const auto finishStopped = [&](int code, std::string notice) {
        const auto lost = log ? log->finish() : 0;
        if (lost)
            notice += "저장하지 못한 제어 기록: " + std::to_string(lost) + "건.\n";
        return finish(view, keyboard, *output, code, notice);
    };
    try {
        if (signals.startupExit())
            return 0;
        requireForegroundTerminal(STDIN_FILENO);
        using raven_control::hal::CanInterface;
        auto transport = std::make_unique<CanInterface>(
            options.device, CanInterface::SocketMode::Nonblocking);
        motors.start(std::move(transport), Clock::now());
        LoopClock clock(control_period, Clock::now());

        while (true) {
            modes.beforePoll(motors, Clock::now());
            motors.poll();
            const auto now = Clock::now();
            const auto state = motors.state(now);
            auto events = keyboard.poll(now);
            const auto exit = signals.poll(now);
            const auto waiting_prompt = modes.promptAwaitingDisplay(state);
            const auto shown = waiting_prompt ? view.promptShownAt(*waiting_prompt) : std::nullopt;
            const auto plan = modes.plan(motors, std::move(events), state, exit, shown, now);
            switch (plan.stage) {
            case Stage::Off:
                motors.runOff(plan, now);
                break;
            case Stage::Enabling:
                motors.enableOrSendZero(plan.activate, now);
                break;
            case Stage::Float:
                motors.runFloat(plan.commands, now);
                break;
            case Stage::Position:
                motors.runPosition(now);
                break;
            case Stage::SafeDescent:
                motors.sendDescent(now);
                break;
            case Stage::Stopping:
                motors.runStopping(plan, now);
                break;
            }
            modes.finishCycle(motors, plan, now);
            if (motors.readyToExit(now)) {
                const bool confirmed = motors.state(now).stop_confirmed;
                return finishStopped(confirmed ? 0 : 3,
                    confirmed ? "\n정지 확인됨 · 종료\n" :
                        "\n정지 미확인: 팔을 받친 채 E-Stop을 누르세요.\n");
            }
            view.publish({now, motors.state(now), modes.prompt(), modes.notice(), clock.stats()});
            clock.waitNext(motors.nextStopWakeup());
        }
    } catch (...) {
        // A display error must never postpone the emergency path.
        if (motors.powersMayBeOn()) {
            try {
                view.publish({Clock::now(), motors.state(Clock::now()), {},
                              "예외: 팔을 받치고 물리 E-Stop을 준비하세요. 최대 10초 뒤 토크가 꺼질 수 있습니다.", {}});
            } catch (...) {
            }
        }
        bool confirmed = false;
        try {
            motors.emergencyShutdown();
            confirmed = motors.state(Clock::now()).stop_confirmed;
        } catch (...) {
            motors.stopAfterException();
        }
        try {
            throw;
        } catch (const std::exception& error) {
            return finishStopped(1, std::string("\n오류: ") + error.what() +
                (confirmed ? "\n정지 확인됨 · 오류 종료\n" :
                             "\n정지 미확인: 팔을 받친 채 E-Stop을 누르세요.\n"));
        } catch (...) {
            return finishStopped(1, confirmed ?
                "\n예상하지 못한 오류 · 정지 확인됨\n" :
                "\n예상하지 못한 오류 · 정지 미확인: 팔을 받친 채 E-Stop을 누르세요.\n");
        }
    }
}

}  // namespace

int main(int argc, char** argv)
{
    try {
        const RuntimeSignals signals;
        const auto options = parseOptions(argc, argv);
        const auto config = raven_control::config::loadMotorRuntimeConfig(options.motors);
        auto limits = raven_control::safety::loadJointLimiters(options.limits);
        auto notice = startupNotice(options, config, limits);
        auto float_setup = raven_control::config::prepareFloat(options.main_config, config, limits);
        auto position_setup = raven_control::config::preparePosition(options.main_config, config, limits, float_setup);
        for (const auto& reason : position_setup.reasons)
            notice += "POSITION 잠금: " + reason + "\n";
        std::unique_ptr<raven_control::logging::ControlLog> log;
        if (float_setup.available() || position_setup.available()) {
            try {
                log = std::make_unique<raven_control::logging::ControlLog>(float_setup.available() ? float_setup.log_directory : position_setup.log_directory);
            } catch (const std::exception& error) {
                float_setup.reasons.push_back(std::string("FLOAT 기록 시작 실패: ") + error.what());
                position_setup.reasons.push_back(std::string("POSITION 기록 시작 실패: ") + error.what());
            }
        }
        MotorSession motors(config, std::move(limits), Clock::now, &float_setup, log.get(), &position_setup);
        requireForegroundTerminal(STDIN_FILENO);
        InstanceLock lock(options.device);
        KeyboardInput keyboard(STDIN_FILENO);
        auto output = std::make_shared<TerminalOutput>(STDIN_FILENO);
        if (!output->write(notice, 1s))
            throw std::runtime_error("시작 경고를 터미널에 모두 표시하지 못했습니다.");
        if (!waitForStartup(keyboard, signals.startupExit())) {
            keyboard.restore();
            (void)output->write("\x1b[?2004l");
            return 0;
        }
        return runController(motors, log.get(), keyboard, output, options, config.control_period, signals);
    } catch (const std::exception& error) {
        std::cerr << "시작 오류: " << error.what() << '\n';
        return 1;
    }
}
