#pragma once

#include "raven_control/config/raven_main_config.hpp"
#include "raven_control/config/position_setup.hpp"
#include "raven_control/control/position_wire.hpp"
#include "raven_control/input/operator_event.hpp"
#include "raven_control/logging/control_log.hpp"
#include "raven_control/runtime/mode_manager.hpp"
#include "raven_control/runtime/robot_state.hpp"

#include <memory>
#include <utility>

namespace raven_control::runtime {

class MotorSession {
public:
    MotorSession(const config::MotorRuntimeConfig& config,
                 safety::JointLimiterMap limits, hal::MotorDriver::Now now = Clock::now,
                 const config::FloatSetup* setup = nullptr, logging::ControlLog* log = nullptr,
                 const config::PositionSetup* position_setup = nullptr);

    // Constructing a session validates configuration without opening CAN.
    void start(std::unique_ptr<hal::CanTransport> transport, Clock::time_point now);
    void poll();
    [[nodiscard]] ModeManager& modes() noexcept { return modes_; }
    void runOff(const CyclePlan& plan, Clock::time_point now);
    void enableOrSendZero(bool activate, Clock::time_point now);
    void runPosition(Clock::time_point now);
    void runFloat(const control::FloatCommands& commands, Clock::time_point now);
    void sendDescent(Clock::time_point now);
    void runStopping(const CyclePlan& plan, Clock::time_point now);
    [[nodiscard]] bool powersMayBeOn() const noexcept;
    using EmergencyWait = std::function<void(Clock::time_point)>;
    void emergencyShutdown(const EmergencyWait& wait = {});
    void applyOffRequests(const OffRequests& requests, Clock::time_point now);
    [[nodiscard]] RobotState state(Clock::time_point now) const;
    [[nodiscard]] bool readyToExit(Clock::time_point now) const;
    [[nodiscard]] Clock::time_point nextStopWakeup() const noexcept;
    void stopAfterException() noexcept;

private:
    friend struct MotorSessionWireTest;
    friend class ModeManager;
    // Enforce the OFF-only wire boundary even if a HAL call changes.
    class OffTransport final : public hal::CanTransport {
    public:
        OffTransport(const config::MotorRuntimeConfig& config, const safety::JointLimiterMap& limits,
                     hal::MotorDriver::Now now);
        void attach(std::unique_ptr<hal::CanTransport> transport);
        bool send(const hal::CanFrame& frame) override;
        hal::CanSendResult sendDetailed(const hal::CanFrame& frame) override;
        void beginEnable() noexcept;
        void permitMit(FloatPhase phase, const control::FloatCommands& commands) noexcept;
        void permitPosition(const std::array<control::PositionWirePermit, 3>& commands,
                            const control::PositionLimits& limits) noexcept;
        void disable() noexcept;
        void allowRunMode(bool allow) noexcept { allow_run_mode_ = allow; }
        hal::CanReceiveResult receive(
            hal::CanFrame& frame, std::chrono::milliseconds timeout) override;
        [[nodiscard]] Clock::time_point nextScheduledStop() const noexcept { return next_scheduled_stop_; }
        [[nodiscard]] bool attached() const noexcept { return transport_ != nullptr; }
        void clearReceiveError() noexcept { receive_error_ = false; }
        [[nodiscard]] bool receiveError() const noexcept { return receive_error_; }
        [[nodiscard]] bool correctedStop() const noexcept { return corrected_stop_; }
        [[nodiscard]] bool rejectedWhilePowered() const noexcept { return rejected_active_; }

    private:
        friend class MotorSession;
        std::unique_ptr<hal::CanTransport> transport_;
        hal::MotorDriver::Now now_;
        Clock::time_point next_scheduled_stop_ = Clock::time_point::min();
        struct Axis {
            std::uint8_t id = 0;
            int sign = 1;
            double zero = 0;
            double ratio = 1;
            double min = 0;
            double max = 0;
        };
        std::array<Axis, 3> axes_{};
        std::array<bool, 3> enabled_sent_{};
        dynamics::JointVector last_torque_{};
        dynamics::JointVector last_kd_{};
        control::FloatCommands permitted_{};
        std::array<control::PositionWirePermit, 3> permitted_position_{};
        const control::PositionLimits* position_limits_ = nullptr;
        bool position_frame_rejected_ = false;
        std::array<std::optional<control::PositionCommand>, 3> last_position_{};
        std::array<std::optional<control::PositionCommand>, 3> last_position_requested_{};
        FloatPhase wire_phase_ = FloatPhase::Off;
        bool authorizing_enable_ = false;
        bool allow_run_mode_ = false;
        bool receive_error_ = false;
        bool corrected_stop_ = false;
        bool rejected_active_ = false;
    };

    void beginStop(Clock::time_point now, bool immediate = false);
    void settleStop(Clock::time_point now);
    void serviceStop(Clock::time_point now, bool immediate = false);
    void requestTelemetry(Clock::time_point now);

    [[nodiscard]] safety::FeedbackSet readFeedback() const;
    [[nodiscard]] dynamics::JointVector normalizedPositions(
        const safety::FeedbackSet& feedback, dynamics::JointVector previous) const;
    [[nodiscard]] dynamics::JointVector feedbackRatios() const noexcept;
    void stopPowered(Clock::time_point now, const char* reason, bool fault);
    void requestFloatTelemetry(Clock::time_point now);
    void resetRunModeRequests(Clock::time_point now);
    void refreshRunModeRequests(Clock::time_point now);
    void sendFloatCommands(control::FloatCommands commands, Clock::time_point now);
    [[nodiscard]] const auto& positionLastSent() const noexcept { return transport_.last_position_; }
    [[nodiscard]] const auto& positionLastRequested() const noexcept { return transport_.last_position_requested_; }
    [[nodiscard]] const auto& positionLastDamping() const noexcept { return transport_.last_kd_; }
    [[nodiscard]] bool positionFullGains() const noexcept;
    enum class PositionSend { Complete, Interrupted, Descend, Stop };
    [[nodiscard]] PositionSend sendPositionBatch(
        const std::array<control::PositionWirePermit, 3>& requested,
        const dynamics::JointVector& alpha, Clock::time_point now);
    void logCycle(const safety::FeedbackSet& feedback, Clock::time_point now) noexcept;

    safety::JointLimiterMap limits_;
    std::chrono::milliseconds feedback_timeout_;
    std::chrono::milliseconds position_request_period_;
    OffTransport transport_;
    hal::MotorDriver driver_;
    hal::MotorDriver::Now now_;
    Clock::duration control_period_;
    const config::FloatSetup* setup_;
    logging::ControlLog* log_;
    const config::PositionSetup* position_setup_;
    config::FloatSetup position_protection_;
    std::optional<control::FloatController> controller_;
    safety::SafetySupervisor safety_;
    ModeManager modes_;
    Clock::time_point last_cycle_{};
    Clock::duration loop_delay_{};
    dynamics::JointVector last_torque_{};
    std::array<Clock::time_point, 3> last_sent_{};
    std::array<bool, 3> sent_{};
    control::FloatCommands last_commands_{};
    std::array<control::PositionCommand,3> position_requested_{};
    Clock::time_point next_fast_position_{};
    Clock::time_point next_fast_voltage_{};
    Clock::time_point run_mode_after_{};
    Clock::time_point next_run_mode_{};
    unsigned blocked_cycles_ = 0;
    bool floated_ = false;
    bool run_mode_requested_ = false;
    bool skip_telemetry_ = false;
    bool emergency_ = false;

    Clock::time_point next_position_request_{};
    Clock::time_point next_voltage_request_{};
    Clock::time_point next_stop_attempt_{};
    bool stop_retry_active_ = false;
    bool reset_requested_ = false;
    bool stop_write_error_ = false;
    bool position_request_failed_ = false;
    bool voltage_request_failed_ = false;
    bool previous_stop_confirmed_ = false;
    bool previous_fault_latched_ = false;
    bool last_poll_failed_ = false;
    bool discarding_delayed_backlog_ = false;
    bool receive_error_edge_ = false;
    std::array<std::optional<hal::MotorStatus>, joint_names.size()> latest_status_{};
    unsigned stop_attempts_ = 0;
    hal::FaultResetResult reset_result_ = hal::FaultResetResult::NotStarted;
};

}  // namespace raven_control::runtime
