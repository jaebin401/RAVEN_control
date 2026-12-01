#pragma once

#include "raven_control/hal/motor_driver.hpp"
#include "raven_control/runtime/loop_clock.hpp"

#include <array>
#include <optional>
#include <string>

namespace raven_control::runtime {

inline constexpr double radians_per_degree = 3.14159265358979323846 / 180.0;
inline constexpr std::array<const char*, 3> joint_names{
    "shoulder_Joint", "upperArm_Joint", "foreArm_Joint"};

struct JointObservation {
    std::string name;
    std::optional<double> position_rad;
    std::optional<Clock::duration> position_age;
    std::optional<double> bus_voltage_v;
    std::optional<Clock::duration> voltage_age;
    std::optional<hal::MotorStatus> motor_status;
    bool position_fresh = false;
    bool voltage_fresh = false;
    bool hard_limit_violation = false;
    bool soft_limit_violation = false;
};

enum class FloatPhase : std::uint8_t {
    Off, Preparing, Enabling, RampUp, ReleaseDamping, Float, Damped,
    SupportDamping, RampDown, SupportCheck, ZeroBeforeStop, Restore, Descent, Stopping,
    ResumeDamping, CompensationInterrupted, Position
};

enum class FloatPromptKind : std::uint8_t { Enable, Resume, CheckSupport, StopDescent, PositionSupport, PositionEntry, PositionUnlock, MotionStart };

struct FloatPrompt {
    std::uint64_t id = 0;
    FloatPromptKind kind = FloatPromptKind::Enable;
    std::optional<Clock::time_point> displayed_at;
};

struct RobotState {
    std::array<JointObservation, joint_names.size()> joints{};
    bool zero_pose_range = false;
    FloatPhase float_phase = FloatPhase::Off;
    double float_alpha = 0;
    std::optional<FloatPrompt> float_prompt;
    std::string float_notice;
    std::string teach_notice,teach_path;
    bool position_active=false,position_locked=false,position_checking=false;
    unsigned position_step=0;
    double jog_remaining_rad=0;
    int position_pending=0;
    std::size_t position_segment=0,position_remaining=0;
    std::size_t teach_points=0;
    bool teach_recording=false;
    std::uint64_t log_lost = 0;
    bool log_failed = false;
    bool exit_requested = false;
    bool stop_confirmed = false;
    bool stop_retry_active = false;
    unsigned stop_attempts = 0;
    bool stop_write_error = false;
    bool corrected_stop_frame = false;
    bool position_request_failed = false;
    bool voltage_request_failed = false;
    bool can_receive_failed = false;
    bool fault_latched = false;
    std::string fault_reason;
    hal::FaultResetResult fault_reset = hal::FaultResetResult::NotStarted;
    std::string fault_reset_failure;
};

[[nodiscard]] JointObservation observeJoint(
    const std::string& name, const hal::MotorFeedback& feedback,
    std::optional<hal::MotorStatus> status, const safety::JointLimiter& limiter,
    Clock::time_point now, Clock::duration feedback_timeout);
[[nodiscard]] bool inZeroPoseRange(const RobotState& state) noexcept;
[[nodiscard]] double zeroPoseMarginRad(const safety::JointLimiter& limiter) noexcept;
[[nodiscard]] bool zeroPoseMarginOk(const safety::JointLimiter& limiter) noexcept;

}  // namespace raven_control::runtime
