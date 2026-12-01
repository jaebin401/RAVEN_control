#pragma once

#include "raven_control/control/position_controller.hpp"
#include "raven_control/safety/stand_guard.hpp"

#include <memory>
#include <string>
#include <vector>

namespace raven_control::config {

struct FloatSetup;

struct PositionSetup {
    control::PositionLimits limits;
    std::optional<safety::StandGuard> stand;
    std::unique_ptr<dynamics::GravityModel> owned_model;
    const dynamics::GravityModel* model = nullptr;
    double voltage_warning_v = 32;
    double temperature_warning_c = 60;
    double overspeed_rad_s = 1.5;
    double gravity_scale = 0;
    std::string log_directory;
    std::uint64_t identity=0;
    std::array<dynamics::JointVector,10> showcase{};
    std::size_t showcase_count=0;
    std::array<double,10> showcase_transition_s{},showcase_hold_s{};
    std::string showcase_error;
    bool motion_enabled = false;
    bool script_enabled = false;
    bool teach_enabled = false;
    std::vector<std::string> reasons;

    [[nodiscard]] bool available() const noexcept
    {
        return model && stand && limits.valid() && reasons.empty();
    }
};

// Runtime configuration is immutable after this startup check. The supplied
// FLOAT model, if present, must outlive the POSITION setup.
[[nodiscard]] PositionSetup preparePosition(const std::string& path,
    const MotorRuntimeConfig& motors, const safety::JointLimiterMap& joint_limits,
    const FloatSetup& floating);

}  // namespace raven_control::config
