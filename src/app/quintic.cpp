#include "raven_control/app/quintic.hpp"

#include <cmath>
#include <stdexcept>

namespace raven_control::app {
namespace {

QuinticPolynomial makeQuintic(
    double start_position,
    double start_velocity,
    double start_acceleration,
    double goal_position,
    double goal_velocity,
    double goal_acceleration,
    double duration_seconds)
{
    if (!std::isfinite(duration_seconds) || duration_seconds <= 0.0)
        throw std::runtime_error("Quintic duration must be positive");
    const double t = duration_seconds;
    const double t2 = t * t;
    const double t3 = t2 * t;
    const double t4 = t3 * t;
    const double t5 = t4 * t;
    const double delta_position = goal_position -
        (start_position + start_velocity * t +
         0.5 * start_acceleration * t2);
    const double delta_velocity =
        goal_velocity - (start_velocity + start_acceleration * t);
    const double delta_acceleration =
        goal_acceleration - start_acceleration;

    QuinticPolynomial polynomial;
    polynomial.coefficient = {{
        start_position,
        start_velocity,
        0.5 * start_acceleration,
        (10.0 * delta_position - 4.0 * delta_velocity * t +
         0.5 * delta_acceleration * t2) / t3,
        (-15.0 * delta_position + 7.0 * delta_velocity * t -
         delta_acceleration * t2) / t4,
        (6.0 * delta_position - 3.0 * delta_velocity * t +
         0.5 * delta_acceleration * t2) / t5,
    }};
    return polynomial;
}

}  // namespace

QuinticSegment makeRestToRestSegment(
    const JointVector& start,
    const JointVector& goal,
    double duration_seconds)
{
    QuinticSegment segment;
    segment.duration_seconds = duration_seconds;
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        segment.joints[index] = makeQuintic(
            start[index], 0.0, 0.0,
            goal[index], 0.0, 0.0,
            duration_seconds);
    }
    return segment;
}

QuinticSegment makeControlledStopSegment(
    const TrajectorySample& start,
    double duration_seconds)
{
    QuinticSegment segment;
    segment.duration_seconds = duration_seconds;
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        const double goal_position =
            start.position[index] +
            0.5 * start.velocity[index] * duration_seconds;
        segment.joints[index] = makeQuintic(
            start.position[index],
            start.velocity[index],
            start.acceleration[index],
            goal_position,
            0.0,
            0.0,
            duration_seconds);
    }
    return segment;
}

const raven_control::safety::JointLimiter& limiterFor(
    const raven_control::safety::JointLimiterMap& limiters,
    std::size_t index)
{
    const auto entry = limiters.find(JOINT_NAMES[index]);
    if (entry == limiters.end()) {
        throw std::runtime_error(
            "Joint limits are missing '" +
            std::string(JOINT_NAMES[index]) + "'");
    }
    return entry->second;
}

void validatePose(
    const JointVector& pose,
    const std::string& pose_name,
    const raven_control::safety::JointLimiterMap& limiters,
    double clearance_rad)
{
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        const auto& limiter = limiterFor(limiters, index);
        if (!limiter.isConfirmed()) {
            throw std::runtime_error(
                "Joint limits are unconfirmed for '" +
                std::string(JOINT_NAMES[index]) + "'");
        }
        const double minimum = limiter.softMinRad() + clearance_rad;
        const double maximum = limiter.softMaxRad() - clearance_rad;
        if (minimum > maximum || pose[index] < minimum ||
            pose[index] > maximum) {
            throw std::runtime_error(
                pose_name + " is outside the required soft-limit "
                "clearance for '" + JOINT_NAMES[index] + "'");
        }
    }
}

bool segmentIsSafe(
    const QuinticSegment& segment,
    const JointBindings& bindings,
    const raven_control::safety::JointLimiterMap& limiters,
    std::string* reason)
{
    constexpr std::size_t SAMPLE_COUNT = 1000;
    for (std::size_t sample_index = 0;
         sample_index <= SAMPLE_COUNT;
         ++sample_index) {
        const double seconds = segment.duration_seconds *
            static_cast<double>(sample_index) /
            static_cast<double>(SAMPLE_COUNT);
        const TrajectorySample sample = segment.sample(seconds);
        for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
            const auto& limiter = limiterFor(limiters, index);
            if (sample.position[index] < limiter.softMinRad() ||
                sample.position[index] > limiter.softMaxRad()) {
                if (reason != nullptr) {
                    *reason = std::string(JOINT_NAMES[index]) +
                        " position leaves its soft range";
                }
                return false;
            }
            if (std::abs(sample.velocity[index]) >
                bindings[index]->position_control.max_slew_rate_rad_s +
                    1e-9) {
                if (reason != nullptr) {
                    *reason = std::string(JOINT_NAMES[index]) +
                        " velocity exceeds max_slew_rate_rad_s";
                }
                return false;
            }
        }
    }
    return true;
}

void validateSegment(
    const QuinticSegment& segment,
    const std::string& name,
    const JointBindings& bindings,
    const raven_control::safety::JointLimiterMap& limiters)
{
    std::string reason;
    if (!segmentIsSafe(segment, bindings, limiters, &reason)) {
        throw std::runtime_error(
            "Unsafe trajectory segment '" + name + "': " + reason);
    }
}

void validateStopEnvelope(
    const QuinticSegment& motion,
    double stop_duration_seconds,
    const std::string& name,
    const JointBindings& bindings,
    const raven_control::safety::JointLimiterMap& limiters)
{
    constexpr std::size_t TRIGGER_SAMPLES = 50;
    for (std::size_t index = 0; index <= TRIGGER_SAMPLES; ++index) {
        const double seconds = motion.duration_seconds *
            static_cast<double>(index) /
            static_cast<double>(TRIGGER_SAMPLES);
        const QuinticSegment stop = makeControlledStopSegment(
            motion.sample(seconds), stop_duration_seconds);
        std::string reason;
        if (!segmentIsSafe(stop, bindings, limiters, &reason)) {
            throw std::runtime_error(
                "Unsafe controlled-stop envelope in '" + name +
                "': " + reason);
        }
    }
}

namespace {

double safeDuration(
    const JointVector& start,
    const JointVector& goal,
    double requested_seconds,
    const JointBindings& bindings)
{
    double duration = requested_seconds;
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        const double required =
            1.875 * std::abs(goal[index] - start[index]) /
            bindings[index]->position_control.max_slew_rate_rad_s;
        duration = std::max(duration, required * 1.05);
    }
    return duration;
}

}  // namespace

std::vector<PlannedSegment> buildSafePlan(
    const TeachSession& session,
    const JointVector& playback_start,
    const JointBindings& bindings,
    const raven_control::safety::JointLimiterMap& limiters)
{
    if (session.poses.empty())
        throw std::runtime_error("At least one taught pose is required");
    validatePose(playback_start, "Playback start pose", limiters, 0.0);
    for (const TaughtPose& pose : session.poses) {
        validatePose(
            pose.position_rad,
            "Taught pose '" + pose.name + "'",
            limiters,
            DEMO_CLEARANCE_RAD);
    }

    std::vector<PlannedSegment> plan;
    plan.reserve(
        static_cast<std::size_t>(session.repeat_count) *
            session.poses.size() + 1);
    JointVector current = playback_start;
    for (std::uint64_t cycle = 0; cycle < session.repeat_count; ++cycle) {
        for (const TaughtPose& pose : session.poses) {
            const double duration = safeDuration(
                current,
                pose.position_rad,
                pose.transition_seconds,
                bindings);
            PlannedSegment segment;
            segment.name = session.repeat_count > 1
                ? "Cycle " + std::to_string(cycle + 1) + " / " + pose.name
                : pose.name;
            segment.trajectory = makeRestToRestSegment(
                current, pose.position_rad, duration);
            segment.hold_seconds = pose.hold_seconds;
            validateSegment(
                segment.trajectory, segment.name, bindings, limiters);
            validateStopEnvelope(
                segment.trajectory,
                session.controlled_stop_seconds,
                segment.name,
                bindings,
                limiters);
            plan.push_back(std::move(segment));
            current = pose.position_rad;
        }
    }

    const double return_duration = safeDuration(
        current,
        playback_start,
        session.return_transition_seconds,
        bindings);
    PlannedSegment return_segment;
    return_segment.name = "Return To Start";
    return_segment.trajectory = makeRestToRestSegment(
        current, playback_start, return_duration);
    validateSegment(
        return_segment.trajectory,
        return_segment.name,
        bindings,
        limiters);
    validateStopEnvelope(
        return_segment.trajectory,
        session.controlled_stop_seconds,
        return_segment.name,
        bindings,
        limiters);
    plan.push_back(std::move(return_segment));
    return plan;
}

}  // namespace raven_control::app
