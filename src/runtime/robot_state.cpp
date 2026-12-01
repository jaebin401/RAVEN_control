#include "raven_control/runtime/robot_state.hpp"

#include <algorithm>
#include <cmath>

namespace raven_control::runtime {

JointObservation observeJoint(
    const std::string& name, const hal::MotorFeedback& feedback,
    std::optional<hal::MotorStatus> status, const safety::JointLimiter& limiter,
    Clock::time_point now, Clock::duration feedback_timeout)
{
    JointObservation view;
    view.name = name;
    view.motor_status = status;
    if (feedback.valid && std::isfinite(feedback.position_rad) &&
        feedback.received_at <= now) {
        view.position_rad = feedback.position_rad;
        view.position_age = now - feedback.received_at;
        view.position_fresh = *view.position_age <= feedback_timeout;
        view.hard_limit_violation = feedback.hard_limit_violation;
        view.soft_limit_violation = feedback.position_rad < limiter.softMinRad() ||
            feedback.position_rad > limiter.softMaxRad();
    }
    if (feedback.bus_voltage_valid && std::isfinite(feedback.bus_voltage_v) &&
        feedback.bus_voltage_received_at <= now) {
        view.bus_voltage_v = feedback.bus_voltage_v;
        view.voltage_age = now - feedback.bus_voltage_received_at;
        view.voltage_fresh = *view.voltage_age <= std::chrono::seconds{2};
    }
    return view;
}

bool inZeroPoseRange(const RobotState& state) noexcept
{
    return std::all_of(state.joints.begin(), state.joints.end(), [](const auto& joint) {
        return joint.position_fresh && joint.position_rad &&
            std::abs(*joint.position_rad) <= 3.0 * radians_per_degree;
    });
}

double zeroPoseMarginRad(const safety::JointLimiter& limiter) noexcept
{
    return std::min(-limiter.softMinRad(), limiter.softMaxRad());
}

bool zeroPoseMarginOk(const safety::JointLimiter& limiter) noexcept
{
    return zeroPoseMarginRad(limiter) >= 2.0 * radians_per_degree;
}

}  // namespace raven_control::runtime
