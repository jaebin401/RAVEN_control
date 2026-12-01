#pragma once

#include "raven_control/input/operator_event.hpp"
#include "raven_control/control/float_controller.hpp"
#include "raven_control/runtime/robot_state.hpp"
#include "raven_control/safety/safety_supervisor.hpp"

#include <cstdint>
#include <optional>

namespace raven_control::runtime {

class MotorSession;
struct ExitSignals;

struct FloatInputs {
    bool stop = false;
    bool request_float = false;
    bool request_off = false;
    bool confirm = false;
    bool quit = false;
    bool disconnected = false;
    std::optional<Clock::time_point> term;
};

struct OffRequests {
    bool stop = false;
    bool begin_fault_reset = false;
    bool exit = false;
};

enum class Stage { Off, Enabling, Float, SafeDescent, Stopping };

struct CyclePlan {
    Stage stage = Stage::Off;
    std::optional<OffRequests> off;
    bool float_owned = true;
    bool activate = false;
    control::FloatCommands commands{};
    const char* stop_reason = nullptr;
    bool fault = false;
};

struct ResetPrompt {
    std::uint64_t id;
    std::string fault_reason;
    bool stop_confirmed;
    std::optional<Clock::time_point> expires_at;
};

class ModeManager {
public:
    [[nodiscard]] OffRequests update(
        const input::OperatorEvents& input, const RobotState& state,
        Clock::time_point now, bool signal_exit = false);
    [[nodiscard]] std::optional<std::uint64_t> promptAwaitingDisplay(
        const RobotState& state) const noexcept;
    [[nodiscard]] CyclePlan plan(MotorSession& motors, input::OperatorEvents events,
                                 const RobotState& state, const ExitSignals& exit,
                                 std::optional<Clock::time_point> prompt_shown, Clock::time_point now);
    void beforePoll(MotorSession& motors, Clock::time_point now);
    [[nodiscard]] CyclePlan planFloat(MotorSession& motors, const FloatInputs& input,
                                      Clock::time_point now);
    void finishCycle(MotorSession& motors, const CyclePlan& plan, Clock::time_point now);
    void armFloatPrompt(std::uint64_t id, Clock::time_point shown) noexcept;
    void armDisplayedPrompt(std::uint64_t id, Clock::time_point now) noexcept;

    [[nodiscard]] const std::optional<ResetPrompt>& prompt() const noexcept { return prompt_; }
    [[nodiscard]] const std::string& notice() const noexcept { return notice_; }

private:
    friend class MotorSession;
    void enter(FloatPhase phase, Clock::time_point now, const char* notice = "");
    void beginPrompt(FloatPromptKind kind);
    void startPreparation(MotorSession& motors, Clock::time_point now);
    void cancelPreparation(MotorSession& motors, const char* notice);
    void enterDescent(MotorSession& motors, Clock::time_point now, const char* notice);
    void interruptCompensation(MotorSession& motors, bool supported,
                               Clock::time_point now, const char* notice);
    void onSendBlocked(MotorSession& motors, Clock::time_point now);
    [[nodiscard]] bool supported(const MotorSession& motors,
                                 const safety::FeedbackSet& feedback, Clock::time_point now,
                                 bool active) const;
    [[nodiscard]] bool safeEnable(const MotorSession& motors,
                                  const safety::FeedbackSet& feedback, Clock::time_point now) const;
    [[nodiscard]] CyclePlan planPowered(MotorSession& motors, const FloatInputs& input,
                                        const safety::FeedbackSet& feedback, Clock::time_point now);
    [[nodiscard]] CyclePlan planFloatTorque(MotorSession& motors, const safety::FloatSafety& safety,
                                            bool supported, Clock::time_point now);
    [[nodiscard]] bool powersMayBeOn() const noexcept;
    void markStopping(Clock::time_point now, const char* reason, bool emergency);
    void updateExitDeadline(bool request_exit, Clock::time_point now);
    [[nodiscard]] bool readyToExit(Clock::time_point now, bool stop_pending,
                                   bool stop_confirmed) const noexcept;

    safety::FeedbackSet cycle_feedback_{};
    FloatPhase phase_ = FloatPhase::Off;
    Clock::time_point phase_start_{};
    const char* float_notice_ = "";
    std::optional<FloatPrompt> float_prompt_;
    std::uint64_t next_float_prompt_ = std::uint64_t{1} << 63;
    dynamics::JointVector positions_{};
    dynamics::JointVector start_positions_{};
    std::optional<Clock::time_point> disconnected_at_;
    std::optional<Clock::time_point> stop_requested_at_;
    std::optional<Clock::time_point> exit_deadline_;
    control::FloatRamp ramp_;
    double last_complete_alpha_ = 0;
    unsigned zero_cycles_ = 0;
    bool float_exit_ = false;
    bool restore_stop_pending_ = false;
    bool restore_gravity_limited_ = false;

    std::optional<ResetPrompt> prompt_;
    std::uint64_t next_prompt_id_ = 1;
    std::string notice_;
};

}  // namespace raven_control::runtime
