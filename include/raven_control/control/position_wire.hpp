#pragma once

#include "raven_control/control/position_controller.hpp"
#include "raven_control/control/position_ramp.hpp"
#include "raven_control/hal/can_interface.hpp"

namespace raven_control::control {

struct PositionWireAxis {
    std::uint8_t motor_id = 0;
    int sign = 1;
    double motor_zero_rad = 0;
};

struct PositionWirePermit {
    PositionCommand expected;
    std::optional<double> fresh_q_rad;
    std::optional<PositionCommand> last_sent;
    bool stationary = false;
    PositionRampPhase phase = PositionRampPhase::Hold;
    double phase_start_kd = 0;
    double wall_kd = 0;
    double phase_start_kp = 0;
};

struct PreparedPositionFrame {
    PositionWirePermit permit;
    bool drive_speed_limited;
    bool target_limited;
};

// Build an inward-rounded command and the independent permit for one axis.
// No frame is emitted here.
[[nodiscard]] std::optional<PreparedPositionFrame> preparePositionFrame(
    const PositionAxisLimits& limits, const PositionWirePermit& requested) noexcept;

// Validation is for one already authorized Type 1 POSITION command only.
// Type 3/4/17 and authorization of the batch belong to the session.
[[nodiscard]] std::optional<PositionCommand> validatePositionFrame(
    const hal::CanFrame& frame, PositionWireAxis axis,
    const PositionAxisLimits& limits, const PositionWirePermit& permit) noexcept;

}  // namespace raven_control::control
