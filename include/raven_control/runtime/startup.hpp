#pragma once

#include "raven_control/config/motor_config.hpp"
#include "raven_control/input/keyboard_input.hpp"
#include "raven_control/safety/joint_limiter.hpp"
#include "raven_control/runtime/loop_clock.hpp"

#include <atomic>
#include <chrono>
#include <csignal>
#include <string>
#include <string_view>

namespace raven_control::runtime {

struct Options {
    std::string device = "can0";
    std::string limits = "config/joint_limits.yaml";
    std::string motors = "config/motor_config.yaml";
    std::string main_config = "config/raven_main.yaml";
};

class TerminalOutput {
public:
    explicit TerminalOutput(int input_fd);
    ~TerminalOutput();
    TerminalOutput(const TerminalOutput&) = delete;
    TerminalOutput& operator=(const TerminalOutput&) = delete;

    [[nodiscard]] bool write(
        std::string_view text, std::chrono::milliseconds budget = {}) const noexcept;

private:
    int fd_ = -1;
};

struct ExitSignals {
    bool quit = false;
    bool hangup = false;
    std::optional<Clock::time_point> term;
};

class RuntimeSignals {
public:
    RuntimeSignals();
    ~RuntimeSignals();
    RuntimeSignals(const RuntimeSignals&) = delete;
    RuntimeSignals& operator=(const RuntimeSignals&) = delete;
    [[nodiscard]] ExitSignals poll(Clock::time_point now) const noexcept;
    [[nodiscard]] const std::atomic<int>& startupExit() const noexcept;

private:
    int read_fd_ = -1;
    int write_fd_ = -1;
};

void requireForegroundTerminal(int input_fd);
[[nodiscard]] Options parseOptions(int argc, char** argv);
[[nodiscard]] std::string startupNotice(
    const Options& options, const config::MotorRuntimeConfig& config,
    const safety::JointLimiterMap& limits);
[[nodiscard]] bool waitForStartup(
    input::KeyboardInput& keyboard, const std::atomic<int>& exit_signal);

}  // namespace raven_control::runtime
