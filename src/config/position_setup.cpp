#include "raven_control/config/position_setup.hpp"

#include "raven_control/config/raven_main_config.hpp"
#include "raven_control/runtime/robot_state.hpp"

#if RAVEN_HAS_YAML_CPP
#include <yaml-cpp/yaml.h>
#endif
#if RAVEN_HAS_PINOCCHIO_DYNAMICS
#include "raven_control/dynamics/pinocchio_gravity_model.hpp"
#endif

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <stdexcept>
#include <string_view>
#include <unordered_set>

namespace raven_control::config {
namespace {

#if RAVEN_HAS_YAML_CPP
using Issues = std::vector<std::string>;

void knownKeys(const YAML::Node& node, std::initializer_list<std::string_view> keys,
               const std::string& path, Issues& issues)
{
    if (!node.IsMap()) {
        issues.push_back(path + " must be a mapping");
        return;
    }

    std::unordered_set<std::string> seen;
    for (const auto& entry : node) {
        if (!entry.first.IsScalar()) {
            issues.push_back(path + " has a nonscalar key");
            continue;
        }
        const auto key = entry.first.Scalar();
        if (std::find(keys.begin(), keys.end(), key) == keys.end() || !seen.insert(key).second)
            issues.push_back(path + ": unknown or duplicate key " + key);
    }
}

YAML::Node child(const YAML::Node& node, const char* key)
{
    if (node.IsMap()) for (const auto& item : node)
        if (item.first.IsScalar() && item.first.Scalar() == key) return item.second;
    return YAML::Node(YAML::NodeType::Null);
}

template <class T>
T get(const YAML::Node& node, const char* key, const std::string& path, Issues& issues)
{
    try {
        const auto value=child(node,key);
        if(value.IsNull() || !value.IsDefined()) {
            issues.push_back(path + ": missing or invalid " + key);
            return {};
        }
        return value.as<T>();
    } catch (const YAML::Exception&) {
        issues.push_back(path + ": missing or invalid " + key);
        return {};
    }
}

bool flag(const YAML::Node& node, const char* key, const std::string& path,
          Issues& issues, bool required)
{
    const auto value = get<std::string>(node, key, path, issues);
    if (value == "true")
        return true;
    if (required || value != "false")
        issues.push_back(path + "." + key + (required ? " is not true" : " must be true or false"));
    return false;
}

dynamics::Vector3 vector(const YAML::Node& node, const char* key,
                         const std::string& path, Issues& issues)
{
    const auto values = get<std::vector<double>>(node, key, path, issues);
    if (values.size() != 3 ||
        !std::all_of(values.begin(), values.end(), [](double v) { return std::isfinite(v); })) {
        issues.push_back(path + "." + key + " must contain three finite values");
        return {};
    }
    return {values[0], values[1], values[2]};
}

safety::StandGeometry readPosition(const std::string& path, PositionSetup& setup)
{
    const auto root = YAML::LoadFile(path);
    auto& issues = setup.reasons;
    knownKeys(root, {"position", "stand", "float_enabled", "hand_limits_confirmed", "voltage_warning_v",
                    "temperature_warning_c", "overspeed_rad_s", "log_directory", "joints"}, path, issues);
    const auto voltage = get<double>(root, "voltage_warning_v", path, issues);
    const auto temperature = get<double>(root, "temperature_warning_c", path, issues);
    const auto speed = get<double>(root, "overspeed_rad_s", path, issues);
    if (!(voltage >= 24 && voltage <= 32) || !(temperature > 0 && temperature <= 60) ||
        !(speed > 0 && speed <= 1.5) ||
        get<std::string>(root, "log_directory", path, issues).empty())
        issues.emplace_back("POSITION requires valid voltage, temperature, overspeed and log settings");
    setup.log_directory = get<std::string>(root,"log_directory",path,issues);
    setup.voltage_warning_v = voltage;
    setup.temperature_warning_c = temperature;
    setup.overspeed_rad_s = speed;
    const auto position = child(root,"position");
    knownKeys(position, {"enabled", "enable_sequence_confirmed", "zero_pose_confirmed",
        "travel_limits_confirmed", "gravity_confirmed", "power_confirmed",
        "motion_enabled", "script_enabled", "teach_enabled"}, "position", issues);
    for (const auto* key : {"enabled", "enable_sequence_confirmed", "zero_pose_confirmed",
                           "travel_limits_confirmed", "gravity_confirmed", "power_confirmed"})
        (void)flag(position, key, "position", issues, true);
    setup.motion_enabled = flag(position, "motion_enabled", "position", issues, false);
    setup.script_enabled = flag(position, "script_enabled", "position", issues, false) && setup.motion_enabled;
    setup.teach_enabled = flag(position, "teach_enabled", "position", issues, false) && setup.motion_enabled;

    const auto stand = child(root,"stand");
    knownKeys(stand, {"geometry_confirmed", "home_corridor_confirmed", "geometry_source",
        "measurement_record", "table_z_m", "required_clearance_m", "access_j1_rad",
        "boxes", "link_envelopes"}, "stand", issues);
    for (const auto* key : {"geometry_confirmed", "home_corridor_confirmed"})
        (void)flag(stand, key, "stand", issues, true);
    const auto source = get<std::string>(stand, "geometry_source", "stand", issues);
#if RAVEN_ALLOW_SIMULATION_GEOMETRY
    if (source != "measured" && source != "simulation")
#else
    if (source != "measured")
#endif
        issues.emplace_back("stand.geometry_source must be measured");
    const auto record = get<std::string>(stand, "measurement_record", "stand", issues);
    if (record.find_first_not_of(" \t\r\n") == std::string::npos)
        issues.emplace_back("stand.measurement_record is required");

    safety::StandGeometry geometry;
    geometry.table_z_m = get<double>(stand, "table_z_m", "stand", issues);
    geometry.required_clearance_m = get<double>(stand, "required_clearance_m", "stand", issues);
    geometry.access_j1_rad = get<double>(stand, "access_j1_rad", "stand", issues);
    const auto boxes = child(stand,"boxes");
    if (!boxes.IsSequence() || boxes.size() == 0 || boxes.size() > 32) {
        issues.emplace_back("stand.boxes must contain measured boxes");
    } else {
        for (std::size_t i = 0; i < boxes.size(); ++i) {
            const auto tag = "stand.boxes[" + std::to_string(i) + "]";
            const auto box = boxes[i];
            knownKeys(box, {"center_m", "size_m", "yaw_rad"}, tag, issues);
            geometry.boxes.push_back({vector(box, "center_m", tag, issues),
                                      vector(box, "size_m", tag, issues),
                                      get<double>(box, "yaw_rad", tag, issues)});
        }
    }
    const auto links = child(stand,"link_envelopes");
    const std::array<const char*, 2> names{"upperArm_link", "foreArm_link"};
    knownKeys(links, {names[0], names[1]}, "stand.link_envelopes", issues);
    for (std::size_t i = 0; i < names.size(); ++i) {
        const std::string tag = std::string("stand.link_envelopes.") + names[i];
        const auto link = child(links,names[i]);
        knownKeys(link, {"capsules"}, tag, issues);
        const auto capsules = child(link,"capsules");
        if (!capsules.IsSequence() || capsules.size() == 0 || capsules.size() > 32) {
            issues.push_back(tag + " must contain measured capsules");
            continue;
        }
        for (std::size_t n = 0; n < capsules.size(); ++n) {
            const auto cap = capsules[n];
            const auto subtag = tag + ".capsules[" + std::to_string(n) + "]";
            knownKeys(cap, {"a_m", "b_m", "radius_m"}, subtag, issues);
            geometry.links[i].push_back({vector(cap, "a_m", subtag, issues),
                                         vector(cap, "b_m", subtag, issues),
                                         get<double>(cap, "radius_m", subtag, issues)});
        }
    }
    return geometry;
}
#endif

}  // namespace

PositionSetup preparePosition(const std::string& path, const MotorRuntimeConfig& motors,
                              const safety::JointLimiterMap& limits, const FloatSetup& floating)
{
    PositionSetup result;
    result.gravity_scale = motors.gravity_compensation.scale;
#if RAVEN_HAS_YAML_CPP
    safety::StandGeometry geometry;
    try {
        geometry = readPosition(path, result);
    } catch (const YAML::Exception& error) {
        result.reasons.push_back(path + ": " + error.what());
    }
#else
    (void)path;
    result.reasons.emplace_back("YAML support is unavailable");
#endif

#if RAVEN_HAS_YAML_CPP
    try {
        const auto demo=YAML::LoadFile((std::filesystem::path(path).parent_path()/"demos/exhibit_showcase.yaml").string());
        const auto points=child(demo,"phases");
        const auto repeat=child(demo,"repeat");
        if(child(demo,"schema_version").as<int>()!=1 || !points.IsSequence() || points.size()<2 || points.size()>10 ||
            child(repeat,"mode").as<std::string>()!="finite" || child(repeat,"count").as<int>()!=1 ||
            child(child(demo,"demo"),"phase_count").as<std::size_t>()!=points.size())
            throw std::runtime_error("자동 반복 형식 또는 반복 횟수 오류");
        result.showcase_count=points.size();
        for(std::size_t n=0;n<points.size();++n) {
            const auto q=child(points[n],"target_from_zero_deg");
            for(std::size_t i=0;i<3;++i) {
                const double value=child(q,runtime::joint_names[i]).as<double>();
                if(!std::isfinite(value)) throw std::runtime_error("유한하지 않은 자동 반복 포인트");
                result.showcase[n][i]=value*runtime::radians_per_degree;
            }
            const auto duration=child(points[n],"transition_s").as<double>();
            const auto hold=child(points[n],"hold_s").as<double>();
            if(!std::isfinite(duration) || !std::isfinite(hold) || duration<0 || hold<0)
                throw std::runtime_error("자동 반복 시간 오류");
            result.showcase_transition_s[n]=duration;result.showcase_hold_s[n]=hold;
        }
    } catch(const std::exception& error) {result.showcase_error=error.what();result.showcase_count=0;}
    // Freeze all inputs before power-on. Runtime certificates compare this exact identity.
    std::uint64_t identity=1469598103934665603ULL;
    const auto feed=[&](const std::string& value){for(unsigned char b:value) {identity^=b;identity*=1099511628211ULL;}};
    for(const auto& file:{path,motors.gravity_compensation.urdf_path}) {
        std::ifstream in(file,std::ios::binary);std::ostringstream data;data<<in.rdbuf();feed(data.str());
    }
    std::ostringstream settings; settings<<std::setprecision(17)<<motors.gravity_compensation.scale;
    for(const auto& joint:motors.joints) settings<<std::quoted(joint.joint_name)<<':'<<joint.position_sign<<':'<<joint.joint_zero_at_motor_rad
        <<':'<<joint.joint_to_motor_ratio<<':'<<joint.position_control.kp<<':'<<joint.position_control.kd
        <<':'<<joint.position_control.max_slew_rate_rad_s<<';';
    for(const auto* name:runtime::joint_names) {
        const auto found=limits.find(name);
        if(found!=limits.end()) settings<<name<<':'<<found->second.softMinRad()<<':'<<found->second.softMaxRad()<<';';
    }
    feed(settings.str());result.identity=identity;
#endif

    // Validate the cheap parts even for a disabled setup so each reason for
    // locking can be shown without loading the URDF or scanning a gravity grid.
    result.limits = control::validatePositionLimits(motors, limits, {});
#if RAVEN_HAS_PINOCCHIO_DYNAMICS && RAVEN_HAS_YAML_CPP
    if (result.reasons.empty() && result.limits.valid()) {
        try {
            const auto* model = dynamic_cast<const dynamics::PinocchioGravityModel*>(floating.model.get());
            if (!model || floating.checked_urdf_path!=motors.gravity_compensation.urdf_path) {
                auto owned = std::make_unique<dynamics::PinocchioGravityModel>(
                    motors.gravity_compensation.urdf_path);
                model = owned.get();
                result.owned_model = std::move(owned);
            }
            dynamics::JointVector lower{}, upper{};
            for (std::size_t i = 0; i < lower.size(); ++i) {
                const auto& config = limits.at(runtime::joint_names[i]).config();
                lower[i] = config.hard_min_rad;
                upper[i] = config.hard_max_rad;
            }
            const bool reuse=floating.checked_gravity_bound && floating.checked_lower==lower &&
                floating.checked_upper==upper && floating.checked_urdf_path==motors.gravity_compensation.urdf_path;
            const auto gravity_bound = reuse ? *floating.checked_gravity_bound : model->conservativeTorqueBounds(lower, upper);
            result.limits = control::validatePositionLimits(motors, limits, gravity_bound);
            result.stand.emplace(geometry, model->standKinematics());
            result.model = model;
        } catch (const std::exception& error) {
            result.reasons.push_back(std::string("POSITION model or stand unavailable: ") + error.what());
        }
    }
#else
    (void)floating;
    result.reasons.emplace_back("Pinocchio POSITION support is unavailable");
#endif
    result.reasons.insert(result.reasons.end(), result.limits.reasons.begin(), result.limits.reasons.end());
    return result;
}

}  // namespace raven_control::config
