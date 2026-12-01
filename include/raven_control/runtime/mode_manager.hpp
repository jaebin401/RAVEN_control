#pragma once

#include "raven_control/input/operator_event.hpp"
#include "raven_control/control/float_controller.hpp"
#include "raven_control/control/position_ramp.hpp"
#include "raven_control/control/position_controller.hpp"
#include "raven_control/sources/motion_source.hpp"
#include "raven_control/control/joint_jog.hpp"
#include "raven_control/teach/clip_storage.hpp"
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
    bool request_position = false;
    int position_request = 0; // 1/2/3, 4 script, 5 playback, 6 jog, 8 home
    int jog_axis = -1;
    int jog_direction = 0;
    int teach_action = 0;
};

struct OffRequests {
    bool stop = false;
    bool begin_fault_reset = false;
    bool exit = false;
};

enum class Stage { Off, Enabling, Float, SafeDescent, Stopping, Position };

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
    void startPreparation(MotorSession& motors, Clock::time_point now, bool position = false);
    void cancelPreparation(MotorSession& motors, const char* notice);
    void enterDescent(MotorSession& motors, Clock::time_point now, const char* notice);
    void interruptCompensation(MotorSession& motors, bool supported,
                               Clock::time_point now, const char* notice);
    [[nodiscard]] CyclePlan planPosition(MotorSession& motors, const FloatInputs& input,
                                         const safety::FeedbackSet& feedback, Clock::time_point now);
    void updateTeach(MotorSession& motors,FloatInputs& input,Clock::time_point now);
    void positionNotice(const char* message,Clock::time_point now) noexcept {
        float_notice_=message;position_notice_until_=now+std::chrono::seconds{1};
    }
    void updatePositionMotion(MotorSession& motors,const FloatInputs& input,
        const safety::FloatSafety& status,Clock::time_point now);
    void beginPositionRelease(MotorSession& motors,bool contact,bool lock);
    void executePosition(MotorSession& motors, Clock::time_point now);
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

    bool position_preparing_ = false;
    bool position_from_float_ = false;
    bool position_locked_hold_ = false;
    Clock::time_point position_notice_until_{};
    const char* position_lock_reason_="POSITION · 잠긴 HOLD";
    bool position_exit_to_float_ = false;
    bool position_exit_requested_ = false;
    control::PositionRamp position_ramp_;
    dynamics::JointVector position_target_{};
    dynamics::JointVector position_alpha_{};
    std::optional<Clock::time_point> position_disconnected_at_;
    dynamics::JointVector position_transition_reference_{};
    std::array<control::PositionDeviation, 3> position_deviation_{};
    bool position_releasing_ = false;
    bool position_release_used_ = false;
    dynamics::JointVector position_release_start_{}, position_release_goal_{};
    double position_release_s_ = 0;
    std::array<std::uint64_t, 3> position_recovery_sequence_{};
    std::array<unsigned, 3> position_recovery_count_{};
    bool position_recovering_ = false;
    bool position_environment_warning_ = false;
    bool position_gravity_limited_=false;
    std::optional<Clock::time_point> position_voltage_safe_since_;
    int position_pending_ = 0;
    bool position_exit_prompt_due_ = false;
    std::unique_ptr<safety::PathChecker> path_checker_;
    sources::MotionSource motion_source_;
    control::JointJog joint_jog_;
    std::optional<safety::PathRequest> path_request_;
    std::uint64_t next_path_id_=1;
    bool position_jog_ready_=false;
    std::size_t position_jog_axis_=0;
    dynamics::JointVector position_jog_goal_{};
    double position_jog_clearance_=0;
    std::array<safety::CheckedPath,2> position_jog_queue_{};
    std::size_t position_jog_queue_size_=0;
    std::optional<Clock::time_point> position_home_arrived_;
    bool position_home_released_=false;
    unsigned position_contact_streak_=0;
    std::uint64_t position_contact_sequence_=0;
    int position_motion_confirmation_=0;
    double position_brake_rate_=0;
    teach::PointRecorder recorder_;
    std::unique_ptr<teach::ClipStorage> clip_storage_;
    std::optional<teach::RecordedPoint> teach_candidate_;
    std::optional<std::uint64_t> teach_candidate_id_;
    std::optional<teach::PointClip> saved_clip_;
    std::optional<std::uint64_t> saving_job_;
    bool saving_may_resume_=false;
    const char* teach_notice_="";
    std::array<char,1024> teach_saved_path_{};
    std::uint64_t next_save_job_=1;
    std::int64_t teach_epoch_offset_ns_=0;

    std::optional<ResetPrompt> prompt_;
    std::uint64_t next_prompt_id_ = 1;
    std::string notice_;
};

}  // namespace raven_control::runtime
