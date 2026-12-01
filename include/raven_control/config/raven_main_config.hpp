#pragma once

#include "raven_control/config/motor_config.hpp"
#include "raven_control/dynamics/gravity_model.hpp"
#include "raven_control/safety/joint_limiter.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace raven_control::config {

inline constexpr dynamics::JointVector float_absolute_torque_nm{3.2, 5.5, 3.5};

struct HandWall {
    double min_rad = 0;
    double max_rad = 0;
    double stiffness_nm_rad = 0;
    double max_torque_nm = 0;
    double kd_nm_s_rad = 0;
};

struct FloatSetup {
    std::array<HandWall, 3> walls{};
    double voltage_warning_v = 32;
    double temperature_warning_c = 60;
    double overspeed_rad_s = 1.5;
    double scale = 0;
    dynamics::JointVector gravity_limit_nm{};
    std::unique_ptr<dynamics::GravityModel> model;
    std::optional<dynamics::JointVector> checked_gravity_bound;
    dynamics::JointVector checked_lower{},checked_upper{};
    std::string checked_urdf_path;
    std::vector<std::string> reasons;
    std::string log_directory;

    [[nodiscard]] bool available() const noexcept { return model && reasons.empty(); }
};

[[nodiscard]] FloatSetup prepareFloat(
    const std::string& path, const MotorRuntimeConfig& motors,
    const safety::JointLimiterMap& limits);
void validateFloatWalls(FloatSetup& setup, const MotorRuntimeConfig& motors,
                        const safety::JointLimiterMap& limits);

}  // namespace raven_control::config
