#pragma once

#include "raven_control/hal/can_interface.hpp"
#include "raven_control/hal/rs02_operation_feedback.hpp"
#include "raven_control/safety/joint_limiter.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace raven_control::hal {

enum class MotorFeedbackSource {
    None,
    MechanicalPosition,
    Operation,
};

[[nodiscard]] const char* toString(
    MotorFeedbackSource source) noexcept;

struct JointMotorConfig {
    std::string joint_name;
    std::uint8_t motor_id = 0;
    int position_sign = 1;
    double joint_zero_at_motor_rad = 0.0;
    double joint_to_motor_ratio = 1.0;
};

struct MotorFeedback {
    double position_rad = 0.0;
    double velocity_rad_s = 0.0;
    double torque_nm = 0.0;
    double temperature_celsius = 0.0;
    double first_run_position_rad = 0.0;
    double first_run_temperature_celsius = 0.0;
    std::uint8_t fault_flags = 0;
    std::uint8_t mode_state = 0;
    double bus_voltage_v = 0.0;
    MotorFeedbackSource source = MotorFeedbackSource::None;
    bool valid = false;
    bool operation_feedback_valid = false;
    bool hard_limit_violation = false;
    bool bus_voltage_valid = false;
    std::uint64_t sample_sequence = 0;
    std::uint64_t operation_sequence = 0;
    std::optional<std::uint8_t> run_mode;
    std::chrono::steady_clock::time_point run_mode_received_at{};
    std::chrono::steady_clock::time_point received_at{};
    std::chrono::steady_clock::time_point operation_received_at{};
    std::chrono::steady_clock::time_point bus_voltage_received_at{};
};

// Type 2 status is also available when Type 2 position is intentionally ignored.
struct MotorStatus {
    std::uint8_t fault_flags = 0;
    std::uint8_t mode_state = 0;
    std::chrono::steady_clock::time_point received_at{};
};

enum class FaultResetResult {
    NotStarted,
    Pending,
    Cleared,
    Failed,
};

enum class MotorCommandResult {
    Sent,
    TargetClamped,
    FeedbackHold,
    NotEnabled,
    UnknownJoint,
    InvalidCommand,
    InvalidFeedback,
    StaleFeedback,
    UnconfirmedLimits,
    HardLimitViolation,
    FaultLatched,
    CanWriteFailure,
    CanWriteWouldBlock,
    HoldNotLatched,
    NotAttempted,
    CanWriteRejected,
};

[[nodiscard]] const char* toString(MotorCommandResult result) noexcept;

class MotorDriver {
public:
    using Clock = std::chrono::steady_clock;
    using Now = std::function<Clock::time_point()>;
    enum class PowerFrameFormat { LegacyEmpty, Rs02ZeroPadded };
    enum class ControlPolicy { Position, Float, Supervised };

    MotorDriver(
        CanTransport& transport,
        std::vector<JointMotorConfig> motor_map,
        safety::JointLimiterMap joint_limiters,
        std::uint8_t host_id = 0xFD,
        std::chrono::milliseconds feedback_timeout =
            std::chrono::milliseconds(250),
        Now now = Clock::now,
        PowerFrameFormat power_format = PowerFrameFormat::LegacyEmpty,
        ControlPolicy control_policy = ControlPolicy::Position);

    MotorDriver(const MotorDriver&) = delete;
    MotorDriver& operator=(const MotorDriver&) = delete;

    [[nodiscard]] MotorCommandResult enableAll();
    // True means all stop frames were written. Use stopConfirmed() for Reset reports.
    [[nodiscard]] bool stopAll();
    // Emergency path: attempt every stop before reading CAN. Confirmation
    // requires a subsequent stop with a clean receive boundary.
    [[nodiscard]] bool stopAllImmediately();
    [[nodiscard]] bool stopConfirmed() const;
    [[nodiscard]] bool allRunConfirmed() const;
    [[nodiscard]] std::optional<MotorStatus> motorStatus(
        const std::string& joint_name) const;

    // An explicit start and confirmation are required. Neither enables a motor.
    [[nodiscard]] FaultResetResult beginFaultReset();
    [[nodiscard]] FaultResetResult confirmFaultReset();
    [[nodiscard]] FaultResetResult cancelFaultReset();
    [[nodiscard]] std::string faultResetFailureReason() const;
    [[nodiscard]] bool requestMechanicalPositions();
    [[nodiscard]] bool requestBusVoltages();
    [[nodiscard]] bool requestRunModes();
    void clearRunModes();
    void emergencyFault(std::string reason);
    std::size_t poll(
        std::size_t max_frames = std::numeric_limits<std::size_t>::max(),
        bool status_only = false);

    [[nodiscard]] MotorCommandResult sendMitCommand(
        const std::string& joint_name,
        double target_position_rad,
        double target_velocity_rad_s,
        double kp,
        double kd,
        double feedforward_torque_nm,
        double* transmitted_joint_torque_nm = nullptr);
    [[nodiscard]] MotorCommandResult sendFeedbackHold(
        const std::string& joint_name,
        double* transmitted_joint_torque_nm = nullptr);

    [[nodiscard]] std::optional<MotorFeedback> feedback(
        const std::string& joint_name) const;
    [[nodiscard]] bool allFeedbackValid() const;
    [[nodiscard]] bool isEnabled() const;
    [[nodiscard]] bool feedbackHoldLatched() const;
    [[nodiscard]] std::string feedbackHoldReason() const;
    [[nodiscard]] bool faultLatched() const;
    [[nodiscard]] std::string faultReason() const;

private:
    struct LastMitCommand {
        double motor_position_rad = 0.0;
        double kp = 0.0;
        double kd = 0.0;
        double motor_torque_nm = 0.0;
        bool valid = false;
    };

    struct Channel {
        JointMotorConfig motor;
        safety::JointLimiter limiter;
        MotorFeedback feedback;
        LastMitCommand last_mit_command;
        std::optional<MotorStatus> status;
    };

    using ChannelMap = std::unordered_map<std::string, Channel>;

    [[nodiscard]] bool feedbackFresh(
        const MotorFeedback& feedback,
        std::chrono::steady_clock::time_point now) const noexcept;
    [[nodiscard]] bool sendEnable(std::uint8_t motor_id);
    [[nodiscard]] bool sendStop(std::uint8_t motor_id);
    [[nodiscard]] bool sendReadMechanicalPosition(
        std::uint8_t motor_id);
    [[nodiscard]] bool sendReadBusVoltage(std::uint8_t motor_id);
    [[nodiscard]] CanSendResult sendMitFrame(
        std::uint8_t motor_id,
        double position_rad,
        double velocity_rad_s,
        double kp,
        double kd,
        double torque_nm);
    [[nodiscard]] bool allLastMitCommandsValidUnlocked() const;
    void reportTransmittedTorqueUnlocked(
        const Channel& channel, double* transmitted_joint_torque_nm) const;
    [[nodiscard]] MotorCommandResult sendFeedbackHoldUnlocked(
        Channel& channel, double* transmitted_joint_torque_nm);
    [[nodiscard]] MotorCommandResult enterFeedbackHoldUnlocked(
        std::string reason,
        Channel& channel,
        double* transmitted_joint_torque_nm);
    [[nodiscard]] bool requestMechanicalPositionsUnlocked();
    [[nodiscard]] bool stopAllUnlocked(bool observe_reset);
    [[nodiscard]] bool allResetReportedUnlocked() const;
    [[nodiscard]] bool clearQueuedFramesUnlocked(bool update_off_feedback);
    void checkRunDeadlineUnlocked(Clock::time_point now);
    void checkFaultResetDeadlineUnlocked(Clock::time_point now);
    void failFaultResetUnlocked(std::string reason);
    void latchFaultUnlocked(std::string reason);
    void processFrameUnlocked(const CanFrame& frame, Clock::time_point now,
                              bool status_only = false);

    CanTransport& transport_;
    ChannelMap channels_;
    std::unordered_map<std::uint8_t, std::string> motor_to_joint_;
    std::uint8_t host_id_;
    const PowerFrameFormat power_format_;
    const ControlPolicy control_policy_;
    std::chrono::milliseconds feedback_timeout_;
    Now now_;
    std::optional<Clock::time_point> run_deadline_;
    Clock::time_point fault_reset_deadline_{};
    FaultResetResult fault_reset_result_ = FaultResetResult::NotStarted;
    std::string fault_reset_failure_reason_;
    bool observing_stop_ = false;
    bool enabled_ = false;
    bool feedback_hold_latched_ = false;
    std::string feedback_hold_reason_;
    bool fault_latched_ = false;
    std::string fault_reason_;
    mutable std::mutex mutex_;
};

}  // namespace raven_control::hal
