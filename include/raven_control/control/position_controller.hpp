#pragma once

#include "raven_control/config/motor_config.hpp"
#include "raven_control/dynamics/gravity_model.hpp"
#include "raven_control/safety/joint_limiter.hpp"

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace raven_control::control {

struct PositionAxisLimits {
    double soft_min_rad = 0;
    double soft_max_rad = 0;
    double max_speed_rad_s = 0;
    double kp_nm_rad = 0;
    double kd_nm_s_rad = 0;
    double gravity_limit_nm = 0;
    double drive_limit_nm = 0;
};

struct PositionLimits {
    std::array<PositionAxisLimits, 3> axes{};
    std::vector<std::string> reasons;

    [[nodiscard]] bool valid() const noexcept { return reasons.empty(); }
};

// The gravity argument is the unscaled, conservative bound over the whole
// hard-limit range, not the largest torque measured along a single path.
[[nodiscard]] PositionLimits validatePositionLimits(
    const config::MotorRuntimeConfig& motors, const safety::JointLimiterMap& limits,
    const dynamics::JointVector& gravity_bound_nm);

struct PositionCommand {
    double q_rad = 0;
    double speed_rad_s = 0;
    double kp_nm_rad = 0;
    double kd_nm_s_rad = 0;
    double feedforward_nm = 0;
};

struct PositionAdjustment {
    PositionCommand command{};
    bool speed_limited = false;
    bool target_limited = false;
};

[[nodiscard]] std::optional<PositionAdjustment> constrainPositionCommand(
    const PositionAxisLimits& limits, PositionCommand requested,
    std::optional<double> fresh_q_rad, double last_sent_speed_rad_s) noexcept;

// Use this on the actual decoded wire values as a second check. The requested
// value must be constrained independently before encoding.
[[nodiscard]] bool positionDriveTorqueAllowed(const PositionAxisLimits& limits,
                                              const PositionCommand& command,
                                              double fresh_q_rad) noexcept;

class PositionDeviation {
public:
    [[nodiscard]] bool observe(std::uint64_t sample, double error_rad,
                               bool drive_speed_limited) noexcept;

private:
    std::optional<std::uint64_t> sample_;
    unsigned error_streak_ = 0;
    unsigned speed_streak_ = 0;
};

}  // namespace raven_control::control
