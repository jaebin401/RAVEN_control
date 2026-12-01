#include "raven_control/control/position_controller.hpp"

#include "raven_control/config/raven_main_config.hpp"
#include "raven_control/hal/rs02_operation_feedback.hpp"
#include "raven_control/runtime/robot_state.hpp"

#include <algorithm>
#include <cmath>

namespace raven_control::control {
namespace {

using runtime::radians_per_degree;
constexpr auto error_cap_rad = 3.0 * radians_per_degree;
constexpr auto error_trip_rad = 2.5 * radians_per_degree;
constexpr auto home_margin_rad = 2.0 * radians_per_degree;
constexpr double position_lsb_rad = 1440.0 * radians_per_degree / 65535.0;
constexpr double speed_lsb_rad_s = 2.0 * hal::RS02_OPERATION_MAX_VELOCITY_RAD_S / 65535.0;
constexpr double kp_lsb = hal::RS02_OPERATION_MAX_KP / 65535.0;
constexpr double kd_lsb = hal::RS02_OPERATION_MAX_KD / 65535.0;
constexpr double torque_lsb_nm = 2.0 * hal::RS02_OPERATION_MAX_TORQUE_NM / 65535.0;

double baseDriveNm(const PositionCommand& command, double q_rad) noexcept
{
    return command.kp_nm_rad * (command.q_rad - q_rad) + command.feedforward_nm;
}

bool finite(const PositionCommand& command) noexcept
{
    return std::isfinite(command.q_rad) && std::isfinite(command.speed_rad_s) &&
        std::isfinite(command.kp_nm_rad) && std::isfinite(command.kd_nm_s_rad) &&
        std::isfinite(command.feedforward_nm);
}

}  // namespace

PositionLimits validatePositionLimits(const config::MotorRuntimeConfig& motors,
                                      const safety::JointLimiterMap& limits,
                                      const dynamics::JointVector& gravity_bound_nm)
{
    using namespace std::chrono_literals;
    PositionLimits result;
    constexpr dynamics::JointVector kp_min{40, 60, 30}, kp_max{50, 60, 30};
    constexpr dynamics::JointVector kd_min{3, 3, 2.5}, kd_max{3.5, 3.5, 3.5};
    const auto& gravity = motors.gravity_compensation;
    if (!motors.position_control_enabled)
        result.reasons.emplace_back("position_control.enabled must be true");
    if (motors.control_period <= 0ms || motors.control_period > 20ms || motors.feedback_timeout <= 60ms)
        result.reasons.emplace_back("POSITION requires a control period in (0,20] ms and feedback timeout >60 ms");
    if (!gravity.enabled || gravity.dry_run || !(gravity.scale >= 0.8 && gravity.scale <= 1.1))
        result.reasons.emplace_back("POSITION requires gravity enabled, dry_run false and 0.8 <= scale <= 1.1");

    for (std::size_t i = 0; i < runtime::joint_names.size(); ++i) {
        const std::string name = runtime::joint_names[i];
        const auto* motor = motors.findJoint(name);
        const auto limiter = limits.find(name);
        if (motor == nullptr || limiter == limits.end()) {
            result.reasons.push_back(name + ": missing motor or joint limit");
            continue;
        }

        const auto& gains = motor->position_control;
        const auto& joint = limiter->second;
        const auto gravity_limit = gravity.max_joint_torque_nm[i];
        const auto drive_limit = config::float_absolute_torque_nm[i];
        if (motor->joint_to_motor_ratio != 1.0)
            result.reasons.push_back(name + ": POSITION requires joint_to_motor_ratio = 1.0");
        if (!(gains.kp >= kp_min[i] && gains.kp <= kp_max[i] &&
              gains.kd >= kd_min[i] && gains.kd <= kd_max[i]))
            result.reasons.push_back(name + ": position gains outside approved range");
        if (!std::isfinite(gains.max_slew_rate_rad_s) || gains.max_slew_rate_rad_s <= 0.0)
            result.reasons.push_back(name + ": invalid position slew rate");
        if (!joint.isConfirmed() || joint.softMinRad() > -home_margin_rad ||
            joint.softMaxRad() < home_margin_rad)
            result.reasons.push_back(name + ": confirmed limits and two degrees of soft-limit clearance required at home");
        const auto bound = gravity_bound_nm[i];
        if (!(std::isfinite(bound) && bound >= 0 && gravity_limit > 0 &&
              1.05 * gravity.scale * bound <= gravity_limit))
            result.reasons.push_back(name + ": gravity bound with reserve exceeds configured limit");
        if (!(gains.kp * error_cap_rad >= 1.25 * 1.11 * bound))
            result.reasons.push_back(name + ": insufficient position authority at error cap");
        if (!(gains.kp * error_cap_rad + gravity_limit <= drive_limit))
            result.reasons.push_back(name + ": position plus gravity exceeds drive torque limit");

        result.axes[i] = {joint.softMinRad(), joint.softMaxRad(),
            std::min(0.35, gains.max_slew_rate_rad_s), gains.kp, gains.kd,
            gravity_limit, drive_limit};
    }
    return result;
}

bool positionDriveTorqueAllowed(const PositionAxisLimits& limits, const PositionCommand& command,
                                double q_rad) noexcept
{
    const auto base = baseDriveNm(command, q_rad);
    const auto drive = base + command.kd_nm_s_rad * command.speed_rad_s;
    return std::abs(base) <= limits.drive_limit_nm && std::abs(drive) <= limits.drive_limit_nm;
}

std::optional<PositionAdjustment> constrainPositionCommand(
    const PositionAxisLimits& limits, PositionCommand requested,
    std::optional<double> fresh_q_rad, double last_sent_speed_rad_s) noexcept
{
    if (!finite(requested) || !std::isfinite(last_sent_speed_rad_s) ||
        requested.q_rad < limits.soft_min_rad || requested.q_rad > limits.soft_max_rad ||
        std::abs(requested.speed_rad_s) > limits.max_speed_rad_s ||
        requested.kp_nm_rad < 0 || requested.kp_nm_rad > limits.kp_nm_rad ||
        requested.kd_nm_s_rad < 0 || requested.kd_nm_s_rad > limits.kd_nm_s_rad)
        return std::nullopt;

    auto command = requested;
    if (fresh_q_rad) {
        if (!std::isfinite(*fresh_q_rad))
            return std::nullopt;
        // Reserve one encoding unit so the decoded target stays inside both
        // the software joint limit and the measured error cap.
        const auto low = std::max(limits.soft_min_rad, *fresh_q_rad - error_cap_rad) + position_lsb_rad;
        const auto high = std::min(limits.soft_max_rad, *fresh_q_rad + error_cap_rad) - position_lsb_rad;
        if (low > high)
            return std::nullopt;
        command.q_rad = std::clamp(command.q_rad, low, high);
        const auto torque_limit = limits.gravity_limit_nm - torque_lsb_nm;
        if (torque_limit < 0)
            return std::nullopt;
        command.feedforward_nm = std::clamp(command.feedforward_nm, -torque_limit, torque_limit);
        const auto base = baseDriveNm(command, *fresh_q_rad);
        const auto reserve = torque_lsb_nm + command.kp_nm_rad * position_lsb_rad +
            kp_lsb * error_cap_rad + command.kd_nm_s_rad * speed_lsb_rad_s +
            kd_lsb * limits.max_speed_rad_s;
        const auto bound = limits.drive_limit_nm - reserve;
        if (std::abs(base) > bound)
            return std::nullopt;
        if (command.kd_nm_s_rad > 0) {
            const auto min = (-bound-base) / command.kd_nm_s_rad;
            const auto max = (bound-base) / command.kd_nm_s_rad;
            command.speed_rad_s = std::clamp(command.speed_rad_s, min, max);
        }
    } else {
        // Keep the last successful feedforward and avoid using an old q.
        // An axis may slow down in its previous direction but not reverse.
        if (std::abs(command.feedforward_nm) > limits.gravity_limit_nm)
            return std::nullopt;
        if (command.speed_rad_s * last_sent_speed_rad_s <= 0)
            command.speed_rad_s = 0;
        else
            command.speed_rad_s = std::copysign(
                std::min(std::abs(command.speed_rad_s), std::abs(last_sent_speed_rad_s)),
                command.speed_rad_s);
    }
    const bool drive_speed_limited = command.speed_rad_s != requested.speed_rad_s;
    const auto magnitude_limit = fresh_q_rad ? limits.max_speed_rad_s :
        std::min(limits.max_speed_rad_s, std::abs(last_sent_speed_rad_s));
    // The encoder truncates in motor coordinates, so either joint direction
    // can acquire up to one unit more magnitude after encoding.
    const auto safe_magnitude = std::min(std::abs(command.speed_rad_s),
                                         std::max(0.0, magnitude_limit - speed_lsb_rad_s));
    command.speed_rad_s = safe_magnitude == 0 ? 0 : std::copysign(safe_magnitude, command.speed_rad_s);
    return PositionAdjustment{command, drive_speed_limited,
                               command.q_rad != requested.q_rad};
}

bool PositionDeviation::observe(std::uint64_t sample, double error_rad,
                                bool drive_speed_limited) noexcept
{
    const auto error = std::abs(error_rad);
    if (error > error_cap_rad)
        return true;
    if (sample != sample_) {
        sample_ = sample;
        error_streak_ = error > error_trip_rad ? std::min(error_streak_ + 1, 3U) : 0;
        speed_streak_ = drive_speed_limited ? std::min(speed_streak_ + 1, 3U) : 0;
    }
    return error_streak_ == 3 || speed_streak_ == 3;
}

}  // namespace raven_control::control
