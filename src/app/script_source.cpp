#include "raven_control/app/quintic.hpp"
#include "raven_control/app/terminal.hpp"
#include "raven_control/logging/motion_logger.hpp"

#include <yaml-cpp/yaml.h>

#include <cmath>
#include <limits>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

namespace raven_control::app {
namespace {

template <typename T>
T requiredValue(
    const YAML::Node& node,
    const char* field,
    const std::string& context)
{
    const YAML::Node value = node[field];
    if (!value) {
        throw std::runtime_error(
            context + " is missing '" + field + "'");
    }
    try {
        return value.as<T>();
    } catch (const YAML::Exception& error) {
        throw std::runtime_error(
            context + " has invalid '" + field + "': " +
            error.what());
    }
}

void requireMap(const YAML::Node& node, const std::string& context)
{
    if (!node || !node.IsMap())
        throw std::runtime_error(context + " must be a map");
}

void requireFiniteNonnegative(
    double value,
    const std::string& field,
    bool allow_zero)
{
    if (!std::isfinite(value) || value < 0.0 ||
        (!allow_zero && value == 0.0)) {
        throw std::runtime_error(
            field + (allow_zero
                ? " must be finite and nonnegative"
                : " must be finite and positive"));
    }
}

}  // namespace

MotionScript loadMotionScript(const std::string& path)
{
    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const YAML::Exception& error) {
        throw std::runtime_error(
            "Cannot load motion script '" + path + "': " +
            error.what());
    }
    requireMap(root, "Motion script root");

    const int schema_version =
        requiredValue<int>(root, "schema_version", "Motion script");
    if (schema_version != 1) {
        throw std::runtime_error(
            "Unsupported motion script schema_version: " +
            std::to_string(schema_version));
    }

    MotionScript script;
    const YAML::Node demo = root["demo"];
    requireMap(demo, "demo");
    script.name = requiredValue<std::string>(demo, "name", "demo");
    if (script.name.empty())
        throw std::runtime_error("demo.name must not be empty");
    script.declared_phase_count =
        requiredValue<std::size_t>(demo, "phase_count", "demo");

    const YAML::Node startup = root["startup"];
    requireMap(startup, "startup");
    const std::string startup_target =
        requiredValue<std::string>(startup, "target", "startup");
    if (startup_target != "joint_zero") {
        throw std::runtime_error(
            "startup.target must be 'joint_zero'");
    }
    script.startup_transition_seconds =
        requiredValue<double>(startup, "transition_s", "startup");
    script.startup_hold_seconds =
        requiredValue<double>(startup, "hold_s", "startup");
    requireFiniteNonnegative(
        script.startup_transition_seconds,
        "startup.transition_s",
        false);
    requireFiniteNonnegative(
        script.startup_hold_seconds,
        "startup.hold_s",
        true);

    const YAML::Node repeat = root["repeat"];
    requireMap(repeat, "repeat");
    const std::string repeat_mode =
        requiredValue<std::string>(repeat, "mode", "repeat");
    if (repeat_mode == "finite") {
        script.repeat_mode = RepeatMode::Finite;
        script.repeat_count =
            requiredValue<std::uint64_t>(repeat, "count", "repeat");
        if (script.repeat_count == 0)
            throw std::runtime_error("repeat.count must be at least 1");
    } else if (repeat_mode == "infinite") {
        script.repeat_mode = RepeatMode::Infinite;
    } else {
        throw std::runtime_error(
            "repeat.mode must be 'finite' or 'infinite'");
    }

    const YAML::Node controlled_stop = root["controlled_stop"];
    requireMap(controlled_stop, "controlled_stop");
    script.controlled_stop_seconds = requiredValue<double>(
        controlled_stop, "duration_s", "controlled_stop");
    requireFiniteNonnegative(
        script.controlled_stop_seconds,
        "controlled_stop.duration_s",
        false);

    const YAML::Node phases = root["phases"];
    if (!phases || !phases.IsSequence())
        throw std::runtime_error("phases must be a sequence");
    if (phases.size() == 0)
        throw std::runtime_error("phases must not be empty");
    if (phases.size() != script.declared_phase_count) {
        throw std::runtime_error(
            "demo.phase_count does not match phases sequence size");
    }

    script.phases.reserve(phases.size());
    for (std::size_t phase_index = 0;
         phase_index < phases.size();
         ++phase_index) {
        const YAML::Node phase_node = phases[phase_index];
        const std::string context =
            "phases[" + std::to_string(phase_index) + "]";
        requireMap(phase_node, context);

        MotionPhase phase;
        phase.name = requiredValue<std::string>(
            phase_node, "name", context);
        if (phase.name.empty())
            throw std::runtime_error(context + ".name must not be empty");
        phase.transition_seconds = requiredValue<double>(
            phase_node, "transition_s", context);
        phase.hold_seconds = requiredValue<double>(
            phase_node, "hold_s", context);
        requireFiniteNonnegative(
            phase.transition_seconds,
            context + ".transition_s",
            false);
        requireFiniteNonnegative(
            phase.hold_seconds,
            context + ".hold_s",
            true);

        const YAML::Node targets = phase_node["target_from_zero_deg"];
        requireMap(targets, context + ".target_from_zero_deg");
        if (targets.size() != JOINT_NAMES.size()) {
            throw std::runtime_error(
                context + ".target_from_zero_deg must contain "
                "exactly three joints");
        }
        for (const auto& entry : targets) {
            const std::string joint_name =
                entry.first.as<std::string>();
            if (std::find(
                    JOINT_NAMES.begin(),
                    JOINT_NAMES.end(),
                    joint_name) == JOINT_NAMES.end()) {
                throw std::runtime_error(
                    context + " contains unknown joint '" +
                    joint_name + "'");
            }
        }
        for (std::size_t joint_index = 0;
             joint_index < JOINT_NAMES.size();
             ++joint_index) {
            const double degrees = requiredValue<double>(
                targets,
                JOINT_NAMES[joint_index],
                context + ".target_from_zero_deg");
            if (!std::isfinite(degrees)) {
                throw std::runtime_error(
                    context + " has a non-finite target for '" +
                    JOINT_NAMES[joint_index] + "'");
            }
            phase.target_rad[joint_index] =
                degreesToRadians(degrees);
        }
        script.phases.push_back(std::move(phase));
    }
    return script;
}

void validateFixedPlan(
    const MotionScript& script,
    const JointBindings& bindings,
    const raven_control::safety::JointLimiterMap& limiters)
{
    const JointVector zero_pose{};
    validatePose(
        zero_pose, "Joint-zero startup pose", limiters,
        DEMO_CLEARANCE_RAD);
    for (const MotionPhase& phase : script.phases) {
        validatePose(
            phase.target_rad,
            "Phase '" + phase.name + "'",
            limiters,
            DEMO_CLEARANCE_RAD);
    }

    JointVector start = zero_pose;
    for (const MotionPhase& phase : script.phases) {
        const QuinticSegment segment = makeRestToRestSegment(
            start, phase.target_rad, phase.transition_seconds);
        validateSegment(segment, phase.name, bindings, limiters);
        validateStopEnvelope(
            segment,
            script.controlled_stop_seconds,
            phase.name,
            bindings,
            limiters);
        start = phase.target_rad;
    }

    const bool repeats =
        script.repeat_mode == RepeatMode::Infinite ||
        script.repeat_count > 1;
    if (repeats) {
        const MotionPhase& first = script.phases.front();
        const QuinticSegment wrap = makeRestToRestSegment(
            start, first.target_rad, first.transition_seconds);
        validateSegment(wrap, "loop wrap", bindings, limiters);
        validateStopEnvelope(
            wrap,
            script.controlled_stop_seconds,
            "loop wrap",
            bindings,
            limiters);
    }
}

double safeStartupDuration(
    const JointVector& current,
    double requested_seconds,
    const JointBindings& bindings)
{
    double duration = requested_seconds;
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        const double required =
            1.875 * std::abs(current[index]) /
            bindings[index]->position_control.max_slew_rate_rad_s;
        duration = std::max(duration, required * 1.05);
    }
    return duration;
}

}  // namespace raven_control::app
