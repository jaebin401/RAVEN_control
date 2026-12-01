#include "raven_control/control/position_wire.hpp"

#include "raven_control/hal/mit_torque_codec.hpp"
#include "raven_control/hal/rs02_operation_feedback.hpp"
#include "raven_control/runtime/robot_state.hpp"

#include <cmath>

namespace raven_control::control {
namespace {

constexpr double position_range_rad = 720.0 * runtime::radians_per_degree;
constexpr double speed_range_rad_s = hal::RS02_OPERATION_MAX_VELOCITY_RAD_S;
constexpr double position_step_rad = 2.0 * position_range_rad / 65535.0;
constexpr double speed_step_rad_s = 2.0 * speed_range_rad_s / 65535.0;
constexpr double torque_step_nm = 2.0 * hal::RS02_OPERATION_MAX_TORQUE_NM / 65535.0;
constexpr double kp_step = hal::RS02_OPERATION_MAX_KP / 65535.0;
constexpr double kd_step = hal::RS02_OPERATION_MAX_KD / 65535.0;

bool near(double actual, double expected, double step) noexcept
{
    return std::abs(actual - expected) <= step + 1e-12;
}

bool validDampingBounds(PositionDampingBounds kd) noexcept
{
    return kd.minimum >= 0 && kd.minimum <= kd.maximum && kd.maximum <= 3.5;
}

PositionDampingBounds stiffnessBounds(const PositionAxisLimits& limits, const PositionWirePermit& p) noexcept
{
    using Phase=PositionRampPhase;
    switch(p.phase) {
    case Phase::StartDamping: case Phase::FloatDamping: case Phase::OffDamping:
    case Phase::OffZero: case Phase::StopReady: return {0,0};
    case Phase::StartStiffness: case Phase::Restore:
        return {std::min(p.phase_start_kp,limits.kp_nm_rad),std::max(p.phase_start_kp,limits.kp_nm_rad)};
    case Phase::OffStiffness: case Phase::FloatStiffness: case Phase::AbortFloatEntry:
        return {0,p.phase_start_kp};
    default: return {limits.kp_nm_rad,limits.kp_nm_rad};
    }
}
bool validStiffness(const PositionAxisLimits& limits, const PositionWirePermit& p, double tolerance) noexcept
{
    const auto bounds=stiffnessBounds(limits,p);
    return std::isfinite(bounds.minimum) && std::isfinite(bounds.maximum) && bounds.minimum>=0 &&
        bounds.maximum<=limits.kp_nm_rad+tolerance &&
        p.expected.kp_nm_rad>=bounds.minimum-tolerance && p.expected.kp_nm_rad<=bounds.maximum+tolerance;
}
}  // namespace

std::optional<PreparedPositionFrame> preparePositionFrame(
    const PositionAxisLimits& limits, const PositionWirePermit& requested) noexcept
{
    const auto kd = positionDampingBounds(requested.phase, requested.phase_start_kd,
                                          limits.kd_nm_s_rad, requested.wall_kd);
    if (((requested.stationary || requested.phase!=PositionRampPhase::Hold) && requested.expected.speed_rad_s!=0) ||
        !validStiffness(limits,requested,0) || !validDampingBounds(kd) ||
        !(requested.expected.kd_nm_s_rad >= kd.minimum - 1e-12 &&
          requested.expected.kd_nm_s_rad <= kd.maximum + 1e-12) ||
        (!requested.fresh_q_rad && !requested.last_sent))
        return std::nullopt;

    auto constrained_limits = limits;
    constrained_limits.kd_nm_s_rad = kd.maximum + 1e-12;
    const auto previous_speed = requested.last_sent ? requested.last_sent->speed_rad_s : 0.0;
    const auto adjusted = constrainPositionCommand(constrained_limits, requested.expected,
                                                   requested.fresh_q_rad, previous_speed);
    if (!adjusted)
        return std::nullopt;

    auto permit = requested;
    permit.expected = adjusted->command;
    return PreparedPositionFrame{permit, adjusted->speed_limited, adjusted->target_limited};
}

std::optional<PositionCommand> validatePositionFrame(
    const hal::CanFrame& frame, PositionWireAxis axis,
    const PositionAxisLimits& limits, const PositionWirePermit& permit) noexcept
{
    if (frame.id > 0x1FFFFFFFU || frame.id >> 24 != 1U ||
        (frame.id & 0xFFU) != axis.motor_id || frame.dlc != 8 ||
        (axis.sign != 1 && axis.sign != -1) || !std::isfinite(axis.motor_zero_rad))
        return std::nullopt;

    const auto word = [&](unsigned i) {
        return (static_cast<unsigned>(frame.data[i]) << 8) | frame.data[i + 1];
    };
    const auto speed_code = word(2);
    const bool zero_speed = speed_code == 32767U || speed_code == 32768U;
    const auto torque_code = static_cast<std::uint16_t>((frame.id >> 8) & 0xFFFFU);
    const PositionCommand actual{
        axis.sign * ((word(0) / 32767.5 - 1.0) * position_range_rad - axis.motor_zero_rad),
        axis.sign * (speed_code / 32767.5 - 1.0) * speed_range_rad_s,
        word(4) * kp_step, word(6) * kd_step, axis.sign * hal::decodeRs02Torque(torque_code)};

    const auto& want = permit.expected;
    if(!std::isfinite(want.q_rad) || !std::isfinite(want.speed_rad_s) || !std::isfinite(want.kp_nm_rad) ||
        !std::isfinite(want.kd_nm_s_rad) || !std::isfinite(want.feedforward_nm) ||
        want.q_rad<limits.soft_min_rad || want.q_rad>limits.soft_max_rad ||
        std::abs(want.speed_rad_s)>limits.max_speed_rad_s || want.kp_nm_rad<0 ||
        want.kp_nm_rad>limits.kp_nm_rad || want.kd_nm_s_rad<0 || want.kd_nm_s_rad>3.5 ||
        std::abs(want.feedforward_nm)>limits.gravity_limit_nm ||
        ((permit.stationary || permit.phase!=PositionRampPhase::Hold) && want.speed_rad_s!=0))return std::nullopt;
    if(permit.fresh_q_rad && (std::abs(want.q_rad-*permit.fresh_q_rad)>3*runtime::radians_per_degree ||
        !positionDriveTorqueAllowed(limits,want,*permit.fresh_q_rad)))return std::nullopt;
    const auto kd = positionDampingBounds(permit.phase, permit.phase_start_kd,
                                           limits.kd_nm_s_rad, permit.wall_kd);
    const bool damping_only = permit.phase == PositionRampPhase::StartDamping ||
        permit.phase == PositionRampPhase::FloatDamping ||
        permit.phase == PositionRampPhase::OffDamping;
    const bool aborting_entry = permit.phase == PositionRampPhase::AbortFloatEntry;
    const auto kp_bounds = stiffnessBounds(limits,permit);
    if (!validStiffness(limits,permit,0) || !validDampingBounds(kd) ||
        !(want.kd_nm_s_rad >= kd.minimum - 1e-12 &&
          want.kd_nm_s_rad <= kd.maximum + 1e-12) ||
        !(actual.kd_nm_s_rad >= kd.minimum - kd_step &&
          actual.kd_nm_s_rad <= kd.maximum + kd_step && actual.kd_nm_s_rad <= 3.5) ||
        actual.kp_nm_rad < kp_bounds.minimum-kp_step || actual.kp_nm_rad > kp_bounds.maximum+kp_step ||
        (damping_only && actual.kp_nm_rad != 0) ||
        (aborting_entry && !(actual.kp_nm_rad <= permit.phase_start_kp + kp_step)))
        return std::nullopt;

    const bool stationary = permit.stationary || permit.phase != PositionRampPhase::Hold;
    if (!near(actual.q_rad, want.q_rad, position_step_rad) ||
        !near(actual.speed_rad_s, want.speed_rad_s, speed_step_rad_s) ||
        !near(actual.kp_nm_rad, want.kp_nm_rad, kp_step) ||
        !near(actual.kd_nm_s_rad, want.kd_nm_s_rad, kd_step) ||
        !near(actual.feedforward_nm, want.feedforward_nm, torque_step_nm) ||
        actual.q_rad < limits.soft_min_rad || actual.q_rad > limits.soft_max_rad ||
        std::abs(actual.speed_rad_s) > limits.max_speed_rad_s ||
        actual.kp_nm_rad > limits.kp_nm_rad + 1e-12 ||
        std::abs(actual.feedforward_nm) > limits.gravity_limit_nm ||
        ((stationary || want.speed_rad_s == 0.0) && !zero_speed))
        return std::nullopt;

    if (permit.fresh_q_rad) {
        if (std::abs(actual.q_rad - *permit.fresh_q_rad) > 3.0 * runtime::radians_per_degree ||
            !positionDriveTorqueAllowed(limits, actual, *permit.fresh_q_rad))
            return std::nullopt;
    } else {
        if (!permit.last_sent)
            return std::nullopt;
        const auto& previous = *permit.last_sent;
        if (!near(actual.kp_nm_rad, previous.kp_nm_rad, kp_step) ||
            !near(actual.kd_nm_s_rad, previous.kd_nm_s_rad, kd_step) ||
            !near(actual.feedforward_nm, previous.feedforward_nm, torque_step_nm) ||
            (!zero_speed && (actual.speed_rad_s * previous.speed_rad_s <= 0 ||
                std::abs(actual.speed_rad_s) > std::abs(previous.speed_rad_s) + 1e-12)))
            return std::nullopt;
    }

    if (permit.last_sent && actual.kp_nm_rad > 0 &&
        std::abs(actual.q_rad - permit.last_sent->q_rad) > 0.015 + position_step_rad) {
        if (!permit.fresh_q_rad ||
            std::abs(actual.q_rad - *permit.fresh_q_rad) >=
                std::abs(permit.last_sent->q_rad - *permit.fresh_q_rad))
            return std::nullopt;
    }
    return actual;
}

}  // namespace raven_control::control
