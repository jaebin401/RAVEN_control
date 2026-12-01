#include "raven_control/control/float_controller.hpp"

#include "raven_control/runtime/robot_state.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace raven_control::control {
using namespace std::chrono_literals;

double fraction(runtime::Clock::duration elapsed, runtime::Clock::duration length) noexcept
{
    return std::clamp(static_cast<double>(elapsed.count()) / length.count(), 0.0, 1.0);
}

void FloatRamp::anchor() noexcept
{
    alpha_from_ = alpha;
    kd_from_ = kd;
}

void FloatRamp::advance(runtime::FloatPhase phase, runtime::Clock::duration elapsed) noexcept
{
    using runtime::FloatPhase;
    switch (phase) {
    case FloatPhase::RampUp:
        kd = 3;
        alpha = fraction(elapsed, 500ms);
        break;
    case FloatPhase::ReleaseDamping:
    case FloatPhase::ResumeDamping:
        kd = kd_from_*(1-fraction(elapsed, 300ms));
        break;
    case FloatPhase::CompensationInterrupted:
    case FloatPhase::Damped:
        kd = kd_from_+(3-kd_from_)*fraction(elapsed, 100ms);
        break;
    case FloatPhase::SupportDamping:
        kd = kd_from_+(3-kd_from_)*fraction(elapsed, 300ms);
        break;
    case FloatPhase::RampDown:
        alpha = alpha_from_*(1-fraction(elapsed, 2s));
        break;
    case FloatPhase::Restore:
        alpha = alpha_from_+(1-alpha_from_)*fraction(elapsed, 200ms);
        kd = kd_from_+(3-kd_from_)*fraction(elapsed, 100ms);
        break;
    default:
        break;
    }
}

bool FloatController::outsideWall(std::size_t joint, double position) const noexcept
{
    const auto& wall = setup_.walls[joint];
    return position >= wall.min_rad && position <= wall.max_rad;
}

void FloatController::reset() noexcept
{
    walls_ = {};
}

void FloatController::disarmWalls() noexcept
{
    walls_ = {};
    for (auto& wall : walls_)
        wall.armed = false;
}

FloatCalculation FloatController::calculate(
    const dynamics::JointVector& positions, const std::array<bool, 3>& stale,
    const std::array<bool, 3>& new_sample, double alpha, double kd,
    runtime::Clock::time_point now, bool use_wall)
{
    const auto g = setup_.model->compute(positions);
    FloatCalculation output;
    for (std::size_t i = 0; i < positions.size(); ++i) {
        auto& command = output.commands[i];
        auto& state = walls_[i];
        const auto& wall = setup_.walls[i];
        const double gravity = g[i] * setup_.scale * alpha;
        const double limit = setup_.gravity_limit_nm[i];
        if (!std::isfinite(gravity))
            throw std::domain_error("Nonfinite FLOAT gravity torque");
        output.gravity_limited |= std::abs(gravity) >= limit;
        command.target_rad = positions[i];
        command.kd_nm_s_rad = kd;
        const double lower = positions[i] - wall.min_rad;
        const double upper = wall.max_rad - positions[i];
        const double margin = std::min(lower, upper);
        constexpr double approach_rad = runtime::radians_per_degree;
        if (!stale[i]) {
            const auto wall_gain = std::clamp(1.0-margin/approach_rad, 0.0, 1.0) *
                wall.kd_nm_s_rad;
            command.kd_nm_s_rad = std::max(kd, wall_gain);
        }
        if (!use_wall)
            state.armed = false;
        else if (!stale[i] && new_sample[i] && outsideWall(i, positions[i]))
            state.armed = true;

        if (stale[i] && !state.suspended) {
            state.suspended = now;
            state.decay_from_nm = state.sent_nm;
        }
        if (state.suspended && !stale[i] && new_sample[i] && outsideWall(i, positions[i]) &&
            now - *state.suspended >= 60ms) {
            state.suspended.reset();
        }

        if (use_wall && state.suspended) {
            const double remaining = 1.0 - fraction(now - *state.suspended, 60ms);
            command.wall_torque_nm = state.decay_from_nm * remaining;
            if (command.wall_torque_nm != 0)
                command.kd_nm_s_rad = std::max(command.kd_nm_s_rad, wall.kd_nm_s_rad);
        } else if (use_wall && state.armed) {
            command.wall_depth_rad = std::max(0.0, -margin);
            if (margin < 0) {
                const double direction = lower < upper ? 1.0 : -1.0;
                command.wall_torque_nm = direction *
                    std::min(wall.stiffness_nm_rad * -margin, wall.max_torque_nm);
            }
        }
        command.torque_nm = std::clamp(gravity, -limit, limit) + command.wall_torque_nm;
    }
    return output;
}

void FloatController::recordSent(std::size_t joint, const FloatCommand& command) noexcept
{
    walls_[joint].sent_nm = command.wall_torque_nm;
}

void FloatController::beginDescent(runtime::Clock::time_point now,
                                  const dynamics::JointVector& last_torque) noexcept
{
    descent_start_ = now;
    descent_from_ = last_torque;
}

FloatCommands FloatController::descent(runtime::Clock::time_point now,
                                       const dynamics::JointVector& positions) const noexcept
{
    FloatCommands commands;
    const double remaining = 1.0 - fraction(now - descent_start_, 500ms);
    for (std::size_t i = 0; i < positions.size(); ++i) {
        commands[i].target_rad = positions[i];
        commands[i].kd_nm_s_rad = 3;
        commands[i].torque_nm = descent_from_[i] * remaining;
    }
    return commands;
}

}  // namespace raven_control::control
