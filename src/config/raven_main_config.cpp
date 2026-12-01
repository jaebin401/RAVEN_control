#include "raven_control/config/raven_main_config.hpp"

#include "raven_control/hal/rs02_operation_feedback.hpp"
#include "raven_control/runtime/robot_state.hpp"

#if RAVEN_HAS_YAML_CPP
#include <yaml-cpp/yaml.h>
#endif
#if RAVEN_HAS_PINOCCHIO_DYNAMICS
#include "raven_control/dynamics/pinocchio_gravity_model.hpp"
#endif

#include <algorithm>
#include <cmath>
#include <string_view>
#include <initializer_list>
#include <stdexcept>

namespace raven_control::config {
namespace {

using runtime::joint_names;
using runtime::radians_per_degree;
constexpr double wall_delay_bound_s = 0.06;

#if RAVEN_HAS_YAML_CPP
void knownKeys(const YAML::Node& node, std::initializer_list<std::string_view> keys,
               const std::string& path, FloatSetup& result, bool root = false)
{
    if (!node.IsMap()) {
        result.reasons.push_back(path + " must be a mapping");
        return;
    }
    std::vector<std::string> seen;
    for (const auto& item : node) {
        if (!item.first.IsScalar()) {
            result.reasons.push_back(path + ": mapping key must be a scalar");
            continue;
        }
        const auto name = item.first.Scalar();
        if (root && (name == "position" || name == "stand"))
            continue; // POSITION reports its own configuration errors.
        if (std::find(keys.begin(), keys.end(), name) == keys.end() ||
            std::find(seen.begin(), seen.end(), name) != seen.end())
            result.reasons.push_back(path + ": unknown or duplicate key " + name);
        seen.push_back(name);
    }
}

template<class T>
T read(const YAML::Node& node, const char* field, FloatSetup& result, const std::string& path)
{
    try {
        return node[field].as<T>();
    } catch (const YAML::Exception&) {
        result.reasons.push_back(path + ": missing or invalid " + field);
        return T{};
    }
}

void readFile(const std::string& path, FloatSetup& result)
{
    const auto root = YAML::LoadFile(path);
    knownKeys(root, {"float_enabled", "hand_limits_confirmed", "voltage_warning_v",
                     "temperature_warning_c", "overspeed_rad_s", "log_directory", "joints"},
              path, result, true);
    for (const auto* flag : {"float_enabled", "hand_limits_confirmed"}) {
        const auto value = read<std::string>(root, flag, result, path);
        if (value != "true")
            result.reasons.push_back(std::string(flag) + " is not true");
    }
    result.voltage_warning_v = read<double>(root, "voltage_warning_v", result, path);
    result.temperature_warning_c = read<double>(root, "temperature_warning_c", result, path);
    result.overspeed_rad_s = read<double>(root, "overspeed_rad_s", result, path);
    result.log_directory = read<std::string>(root, "log_directory", result, path);
    const auto joints = root["joints"];
    knownKeys(joints, {joint_names[0], joint_names[1], joint_names[2]}, "joints", result);
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
        const std::string name = joint_names[i];
        const auto axis = joints.IsMap() ? joints[name] : YAML::Node{};
        knownKeys(axis, {"wall_min_rad", "wall_max_rad", "wall_k_nm_rad",
                         "wall_max_torque_nm", "wall_kd_nm_s_rad"}, name, result);
        result.walls[i] = {
            read<double>(axis, "wall_min_rad", result, name),
            read<double>(axis, "wall_max_rad", result, name),
            read<double>(axis, "wall_k_nm_rad", result, name),
            read<double>(axis, "wall_max_torque_nm", result, name),
            read<double>(axis, "wall_kd_nm_s_rad", result, name)};
    }
}
#endif

}  // namespace

void validateFloatWalls(FloatSetup& setup, const MotorRuntimeConfig& motors,
                        const safety::JointLimiterMap& limits)
{
    using namespace std::chrono_literals;
    if (motors.control_period > 20ms || motors.feedback_timeout <= 60ms)
        setup.reasons.push_back("FLOAT requires a control period <=20 ms and feedback timeout >60 ms");
    const auto& gravity = motors.gravity_compensation;
    if (!gravity.enabled || gravity.dry_run || !(gravity.scale > 0 && gravity.scale <= 1.1))
        setup.reasons.push_back("gravity compensation requires enabled, dry_run false and 0 < scale <= 1.1");
    setup.scale = gravity.scale;
    setup.gravity_limit_nm = gravity.max_joint_torque_nm;
    if (!(setup.voltage_warning_v >= 24 && setup.voltage_warning_v <= 32))
        setup.reasons.push_back("voltage_warning_v must be in [24, 32] V");
    if (!(setup.temperature_warning_c > 0 && setup.temperature_warning_c <= 60))
        setup.reasons.push_back("temperature_warning_c must be in (0, 60] C");
    if (!(setup.overspeed_rad_s > 0 && setup.overspeed_rad_s <= 1.5))
        setup.reasons.push_back("overspeed_rad_s must be in (0, 1.5] rad/s");
    if (setup.log_directory.empty())
        setup.reasons.push_back("log_directory is empty");
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
        const std::string name = joint_names[i];
        const auto& wall = setup.walls[i];
        const auto found = limits.find(name);
        const auto* motor = motors.findJoint(name);
        if (found == limits.end() || !motor) {
            setup.reasons.push_back(name + ": missing joint configuration");
            continue;
        }
        const auto& limiter = found->second;
        const double lower = limiter.config().hard_min_rad;
        const double upper = limiter.config().hard_max_rad;
        if (!(limiter.softMaxRad()-limiter.softMinRad() >
              2*(1440*radians_per_degree/65535)/motor->joint_to_motor_ratio))
            setup.reasons.push_back(name + ": no representable safe MIT target");
        if (!limiter.isConfirmed())
            setup.reasons.push_back(name + ": hard limits are unconfirmed");
        if (!(upper >= 2*radians_per_degree && lower <= -2*radians_per_degree &&
              wall.min_rad <= -radians_per_degree && wall.max_rad >= radians_per_degree))
            setup.reasons.push_back(name + ": 0 rad clearance is insufficient");
        if (!(wall.stiffness_nm_rad > 0 && wall.stiffness_nm_rad <= 33.3 &&
              wall.max_torque_nm > 0 &&
              wall.kd_nm_s_rad >= 1.5*wall.stiffness_nm_rad*wall_delay_bound_s &&
              wall.kd_nm_s_rad <= 3))
            setup.reasons.push_back(name + ": invalid wall torque, stiffness or damping");
        if (!(wall.stiffness_nm_rad * (wall.min_rad - lower - radians_per_degree) >= wall.max_torque_nm &&
              wall.stiffness_nm_rad * (upper - wall.max_rad - radians_per_degree) >= wall.max_torque_nm))
            setup.reasons.push_back(name + ": wall must reach maximum torque before the final 1 degree");
        const double total = setup.gravity_limit_nm[i] + wall.max_torque_nm;
        const double joint_torque_step = 2*hal::RS02_OPERATION_MAX_TORQUE_NM*
            motor->joint_to_motor_ratio/65535;
        if (!(setup.gravity_limit_nm[i] > 0 && total <= float_absolute_torque_nm[i] &&
              joint_torque_step < float_absolute_torque_nm[i] &&
              total / motor->joint_to_motor_ratio <= hal::RS02_OPERATION_MAX_TORQUE_NM))
            setup.reasons.push_back(name + ": configured gravity and wall exceed a torque limit");
    }
}

FloatSetup prepareFloat(const std::string& path, const MotorRuntimeConfig& motors,
                        const safety::JointLimiterMap& limits)
{
    FloatSetup setup;
#if RAVEN_HAS_YAML_CPP
    try {
        readFile(path, setup);
    } catch (const YAML::Exception& error) {
        setup.reasons.push_back(path + ": " + error.what());
    }
#else
    setup.reasons.push_back(path + ": YAML support is unavailable");
#endif
    validateFloatWalls(setup, motors, limits);
#if RAVEN_HAS_PINOCCHIO_DYNAMICS
    try {
        auto model = std::make_unique<dynamics::PinocchioGravityModel>(
            motors.gravity_compensation.urdf_path);
        dynamics::JointVector low{}, high{};
        for (std::size_t i = 0; i < joint_names.size(); ++i) {
            const auto& limit = limits.at(joint_names[i]).config();
            low[i] = limit.hard_min_rad;
            high[i] = limit.hard_max_rad;
        }
        if (setup.reasons.empty()) {
            const auto bound = model->conservativeTorqueBounds(low, high);
            setup.checked_gravity_bound=bound;setup.checked_lower=low;setup.checked_upper=high;
            setup.checked_urdf_path=motors.gravity_compensation.urdf_path;
            for (std::size_t i = 0; i < joint_names.size(); ++i) {
                if (!(1.05 * setup.scale * bound[i] <= setup.gravity_limit_nm[i]))
                    setup.reasons.push_back(std::string(joint_names[i]) +
                                            ": gravity range plus 5% exceeds limit");
            }
        }
        if (setup.reasons.empty())
            setup.model = std::move(model);
    } catch (const std::exception& error) {
        setup.reasons.push_back(std::string("URDF gravity bounds unavailable: ") + error.what());
    }
#else
    setup.reasons.push_back("Pinocchio is disabled");
#endif
    return setup;
}

}  // namespace raven_control::config
