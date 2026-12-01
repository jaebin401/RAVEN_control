#include "raven_control/control/joint_trajectory.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace raven_control::control {
namespace {

constexpr double brake_duration_s = 0.35;
constexpr double max_step_s = 0.04;

double integratedBrake(double x) noexcept
{
    return brake_duration_s * (x - x*x*x + 0.5*x*x*x*x);
}

}  // namespace

JointTrajectory::JointTrajectory(const dynamics::JointVector& start_rad,
                                 const dynamics::JointVector& end_rad,
                                 const dynamics::JointVector& max_speed_rad_s,
                                 double requested_seconds)
    : start_rad_(start_rad), end_rad_(end_rad), duration_s_(std::max(1.5, requested_seconds))
{
    if (!std::isfinite(requested_seconds) || requested_seconds < 0)
        throw std::invalid_argument("Invalid trajectory duration");
    for (std::size_t i = 0; i < start_rad_.size(); ++i) {
        const auto distance_rad = std::abs(end_rad_[i] - start_rad_[i]);
        const auto speed = max_speed_rad_s[i];
        if (!std::isfinite(distance_rad) || !(speed > 0 && speed <= 0.35))
            throw std::invalid_argument("Invalid joint trajectory limit or endpoint");
        duration_s_ = std::max({duration_s_, 1.875*distance_rad/speed, std::sqrt(5.774*distance_rad)});
    }
    if (!std::isfinite(duration_s_))
        throw std::invalid_argument("Unrepresentable trajectory duration");
}

TrajectoryPoint JointTrajectory::sample(double elapsed_s) const noexcept
{
    if (!(elapsed_s > 0))
        return {start_rad_, {}};
    if (elapsed_s >= duration_s_)
        return {end_rad_, {}};
    const auto t = elapsed_s / duration_s_;
    const auto t2 = t*t;
    const auto fraction = t2*t*(10 + t*(-15 + 6*t));
    const auto derivative = 30*t2*(1-t)*(1-t)/duration_s_;
    TrajectoryPoint result;
    for (std::size_t i = 0; i < start_rad_.size(); ++i) {
        const auto distance_rad = end_rad_[i] - start_rad_[i];
        result.positions_rad[i] = start_rad_[i] + distance_rad*fraction;
        result.velocities_rad_s[i] = distance_rad*derivative;
    }
    return result;
}

TrajectoryCursor::Tick TrajectoryCursor::preview(double delta_s) const noexcept
{
    const auto delta = std::isfinite(delta_s) ? std::clamp(delta_s, 0.0, max_step_s) : 0.0;
    double rate = 1.0;
    double advance = delta;
    double brake_s = brake_s_;
    if (braking_) {
        brake_s = std::min(brake_s_ + delta, brake_duration_s);
        const auto old = brake_s_ / brake_duration_s;
        const auto next = brake_s / brake_duration_s;
        advance = integratedBrake(next) - integratedBrake(old);
        rate = std::max(0.0, 1.0 - (3*next*next - 2*next*next*next));
    }
    const auto elapsed = std::min(elapsed_s_ + advance, path_.durationS());
    auto point = path_.sample(elapsed);
    for (auto& speed : point.velocities_rad_s)
        speed *= rate;
    return {point, elapsed, brake_s, rate, elapsed == path_.durationS() || rate == 0.0};
}

void TrajectoryCursor::commit(const Tick& accepted) noexcept
{
    elapsed_s_ = accepted.elapsed_s;
    brake_s_ = accepted.brake_s;
}

}  // namespace raven_control::control
