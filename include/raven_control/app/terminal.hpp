#pragma once

#include "raven_control/hal/motor_driver.hpp"

#include <csignal>
#include <optional>
#include <termios.h>

namespace raven_control::app {

extern volatile std::sig_atomic_t stop_requested;
void handleSignal(int);
bool keyAvailable();
std::optional<char> readKey();

class TerminalMode {
public:
    TerminalMode();
    ~TerminalMode();
    TerminalMode(const TerminalMode&) = delete;
    TerminalMode& operator=(const TerminalMode&) = delete;
    void enableRaw();
    void restore() noexcept;

private:
    termios original_{};
    bool raw_enabled_ = false;
};

class StopGuard {
public:
    explicit StopGuard(hal::MotorDriver& driver) : driver_(driver) {}
    ~StopGuard() { if (active_) (void)driver_.stopAll(); }
    void release() noexcept { active_ = false; }

private:
    hal::MotorDriver& driver_;
    bool active_ = true;
};

}  // namespace raven_control::app
