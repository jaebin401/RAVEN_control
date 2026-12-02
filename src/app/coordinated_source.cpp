#include "raven_control/app/quintic.hpp"
#include "raven_control/app/terminal.hpp"
#include "raven_control/logging/motion_logger.hpp"

#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <utility>

namespace raven_control::app {
namespace {

constexpr std::chrono::milliseconds TRANSITION_DURATION{4000};
constexpr std::chrono::milliseconds POSE_HOLD_DURATION{750};
constexpr std::size_t DIAGNOSTIC_RESERVE_SAMPLES = 30000;

// Edit these values in degrees. upperArm and foreArm deliberately use
// opposite signs in both poses.
constexpr std::array<double, 3> POSE_A_OFFSET_DEG{
    50.0,
    -40.0,
    30.0,
};
constexpr std::array<double, 3> POSE_B_OFFSET_DEG{
    -10.0,
    0.5,
    -12.0,
};
constexpr std::array<double, 3> HOME_OFFSET_DEG{
    0.0,
    0.0,
    0.0,
};

static_assert(
    POSE_A_OFFSET_DEG[1] * POSE_A_OFFSET_DEG[2] < 0.0,
    "upperArm and foreArm must move in opposite directions");
static_assert(
    POSE_B_OFFSET_DEG[1] * POSE_B_OFFSET_DEG[2] < 0.0,
    "upperArm and foreArm must move in opposite directions");

using JointPositions = JointVector;
using JointTorques = JointVector;
struct GravityControlState {
    control::MitCommandPipeline& pipeline;
    SourceContext& context;
};
struct CommandDispatch {
    bool feedback_hold = false;
    JointTorques feedforward_torque_nm{};
    raven_control::control::GravityFeedforwardResult gravity;
};

struct DiagnosticState {
    std::uint64_t cycle_index = 0;
    JointPositions previous_feedback{};
    std::array<std::chrono::steady_clock::time_point, JOINT_NAMES.size()>
        previous_feedback_at{};
    std::array<bool, JOINT_NAMES.size()> feedback_initialized{};
    JointPositions estimated_actual_velocity{};
};

double quinticSmoothstep(double u)
{
    const double clamped = std::clamp(u, 0.0, 1.0);
    const double u2 = clamped * clamped;
    const double u3 = u2 * clamped;
    return u3 * (10.0 + clamped * (-15.0 + 6.0 * clamped));
}

double quinticSmoothstepDerivative(double u)
{
    const double clamped = std::clamp(u, 0.0, 1.0);
    const double one_minus_u = 1.0 - clamped;
    return 30.0 * clamped * clamped *
           one_minus_u * one_minus_u;
}

bool abortKeyPressed(GravityControlState& gravity)
{
    const auto key = gravity.context.readMotionKey();
    if (!key)
        return false;
    if (*key == 'g' || *key == 'G') {
        const bool enabled = !gravity.pipeline.gravityEnabled();
        gravity.pipeline.setGravityEnabled(
            enabled, std::chrono::steady_clock::now());
        std::cout
            << "\nGravity compensation "
            << (enabled ? "ON" : "OFF")
            << (gravity.pipeline.gravityConfig().dry_run ? " [DRY-RUN]" : "")
            << " (configured ramp and limits apply)\n"
            << std::flush;
        return false;
    }
    return *key == ' ' || *key == 'q' || *key == 'Q';
}

JointPositions offsetPose(
    const JointPositions& home,
    const std::array<double, JOINT_NAMES.size()>& offset_deg)
{
    JointPositions target{};
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        target[index] =
            home[index] + degreesToRadians(offset_deg[index]);
    }
    return target;
}

void validatePlan(
    const JointPositions& home,
    const std::array<CoordinatedPose, 3>& plan,
    const JointBindings& bindings,
    const raven_control::safety::JointLimiterMap& limiters)
{
    JointPositions segment_start = home;
    const double duration_seconds =
        std::chrono::duration<double>(TRANSITION_DURATION).count();

    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        const auto limiter_entry = limiters.find(JOINT_NAMES[index]);
        if (limiter_entry == limiters.end()) {
            throw std::runtime_error(
                "Joint limits are missing '" +
                std::string(JOINT_NAMES[index]) + "'");
        }

        const auto& limiter = limiter_entry->second;
        if (!limiter.isConfirmed()) {
            throw std::runtime_error(
                "Joint limits are unconfirmed for '" +
                std::string(JOINT_NAMES[index]) + "'");
        }
        if (limiter.isHardViolation(home[index]) ||
            home[index] < limiter.softMinRad() ||
            home[index] > limiter.softMaxRad()) {
            throw std::runtime_error(
                "Start position is outside the soft range for '" +
                std::string(JOINT_NAMES[index]) + "'");
        }
    }

    for (const CoordinatedPose& pose : plan) {
        for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
            const auto& limiter = limiters.at(JOINT_NAMES[index]);
            const double target = pose.target_rad[index];
            if (target < limiter.softMinRad() ||
                target > limiter.softMaxRad()) {
                throw std::runtime_error(
                    std::string(pose.name) +
                    " is outside the soft range for '" +
                    JOINT_NAMES[index] + "'");
            }

            // Quintic smoothstep has a peak slope of 1.875.
            const double peak_velocity =
                1.875 *
                std::abs(target - segment_start[index]) /
                duration_seconds;
            if (peak_velocity >
                bindings[index]->
                    position_control.max_slew_rate_rad_s) {
                throw std::runtime_error(
                    std::string(pose.name) +
                    " exceeds max_slew_rate_rad_s for '" +
                    JOINT_NAMES[index] + "'");
            }
        }
        segment_start = pose.target_rad;
    }
}

void printPlan(
    const JointPositions& home,
    const std::array<CoordinatedPose, 3>& plan)
{
    std::cout
        << "\nCoordinated demo plan (joint coordinates)\n"
        << "UpperArm and ForeArm move with opposite signs.\n"
        << std::fixed << std::setprecision(1);

    auto printPose = [](const char* name, const JointPositions& pose) {
        std::cout << std::setw(8) << name << " : ";
        for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
            std::cout
                << JOINT_NAMES[index] << '='
                << std::setw(6)
                << radiansToDegrees(pose[index])
                << " deg";
            if (index + 1 < JOINT_NAMES.size())
                std::cout << " | ";
        }
        std::cout << '\n';
    };

    printPose("Start", home);
    for (const CoordinatedPose& pose : plan)
        printPose(pose.name, pose.target_rad);
}

void printStatus(
    const char* phase_name,
    raven_control::hal::MotorDriver& driver,
    const JointPositions& target,
    const GravityControlState& gravity)
{
    std::cout
        << "\r\033[K" << std::setw(8) << phase_name << " | "
        << "G:" << (gravity.pipeline.gravityEnabled() ? "ON " : "OFF")
        << (gravity.pipeline.gravityConfig().dry_run ? "DRY " : "LIVE ")
        << '(' << std::setw(3)
        << static_cast<int>(std::round(
               gravity.pipeline.gravityRampFactor() * 100.0))
        << "%) | "
        << std::fixed << std::setprecision(1);
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        const auto feedback = driver.feedback(JOINT_NAMES[index]);
        const double actual =
            feedback && feedback->valid
            ? radiansToDegrees(feedback->position_rad)
            : 0.0;
        std::cout
            << "T:" << std::setw(6)
            << radiansToDegrees(target[index])
            << " A:" << std::setw(6) << actual;
        if (index + 1 < JOINT_NAMES.size())
            std::cout << " | ";
    }
    std::cout << std::flush;
}

CommandDispatch sendTargets(
    const JointBindings& bindings,
    const JointPositions& target,
    const JointPositions& target_velocity,
    GravityControlState& gravity)
{
    CommandDispatch dispatch;
    raven_control::control::MitCommandPipeline::Commands commands{};
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        commands[index].target_position_rad = target[index];
        commands[index].target_velocity_rad_s = target_velocity[index];
        commands[index].kp = bindings[index]->position_control.kp;
        commands[index].kd = bindings[index]->position_control.kd;
    }
    const auto result = gravity.pipeline.send(
        commands, std::chrono::steady_clock::now());
    if (!result.all_sent && !result.feedback_hold)
        throw std::runtime_error("MIT pipeline failed: " + result.error);
    dispatch.feedback_hold = result.feedback_hold;
    dispatch.gravity = result.gravity;
    dispatch.feedforward_torque_nm = result.final_feedforward_torque_nm;
    return dispatch;
}

void recordDiagnosticSample(
    raven_control::logging::MotionLogger& logger,
    DiagnosticState& state,
    const char* phase_name,
    std::chrono::steady_clock::time_point scheduled_at,
    std::chrono::steady_clock::time_point cycle_started_at,
    const raven_control::config::MotorRuntimeConfig& config,
    const JointBindings& bindings,
    raven_control::hal::MotorDriver& driver,
    const JointPositions& target,
    const JointPositions& target_velocity,
    const JointTorques& feedforward_torque_nm,
    const raven_control::control::GravityFeedforwardResult& gravity)
{
    const auto observed_at = std::chrono::steady_clock::now();

    raven_control::logging::MotionSample sample;
    sample.cycle_index = state.cycle_index++;
    sample.phase = phase_name;
    sample.scheduled_at = scheduled_at;
    sample.actual_at = cycle_started_at;
    sample.control_period =
        std::chrono::duration_cast<std::chrono::microseconds>(
            config.control_period);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
        raven_control::logging::JointMotionSample joint_sample;
        joint_sample.command_position_rad = target[index];
        joint_sample.trajectory_velocity_rad_s =
            target_velocity[index];
        joint_sample.sent_velocity_rad_s = target_velocity[index];
        joint_sample.sent_feedforward_torque_nm =
            feedforward_torque_nm[index];
        joint_sample.raw_gravity_torque_nm =
            gravity.raw_gravity_torque_nm[index];
        joint_sample.ramped_gravity_torque_nm =
            gravity.ramped_gravity_torque_nm[index];
        joint_sample.limited_gravity_torque_nm =
            gravity.limited_gravity_torque_nm[index];
        joint_sample.gravity_scale = gravity.scale;
        joint_sample.gravity_ramp_factor = gravity.ramp_factor;
        joint_sample.gravity_enabled = gravity.enabled;
        joint_sample.gravity_dry_run = gravity.dry_run;
        joint_sample.gravity_input_valid = gravity.input_valid;
        joint_sample.gravity_torque_clamped =
            gravity.torque_clamped[index];
        joint_sample.kp = raven_control::config::effectivePositionKp(
            config, bindings[index]->position_control.kp);
        joint_sample.kd = raven_control::config::effectivePositionKd(
            config, bindings[index]->position_control.kd);

        const auto feedback = driver.feedback(JOINT_NAMES[index]);
        if (feedback && feedback->valid) {
            joint_sample.feedback_valid = true;
            joint_sample.actual_position_rad = feedback->position_rad;
            joint_sample.feedback_age_ms =
                std::chrono::duration<double, std::milli>(
                    observed_at - feedback->received_at).count();

            const bool operation_feedback_fresh =
                feedback->operation_feedback_valid &&
                observed_at - feedback->operation_received_at <=
                    config.feedback_timeout;
            if (operation_feedback_fresh) {
                joint_sample.operation_feedback_valid = true;
                joint_sample.operation_feedback_age_ms =
                    std::chrono::duration<double, std::milli>(
                        observed_at -
                        feedback->operation_received_at).count();
                joint_sample.measured_torque_nm = feedback->torque_nm;
                joint_sample.motor_temperature_celsius =
                    feedback->temperature_celsius;
                joint_sample.motor_fault_flags = feedback->fault_flags;
                joint_sample.motor_mode_state = feedback->mode_state;
            } else {
                joint_sample.operation_feedback_age_ms = nan;
                joint_sample.measured_torque_nm = nan;
                joint_sample.motor_temperature_celsius = nan;
            }

            if (state.feedback_initialized[index] &&
                feedback->received_at >
                    state.previous_feedback_at[index]) {
                const double feedback_dt_seconds =
                    std::chrono::duration<double>(
                        feedback->received_at -
                        state.previous_feedback_at[index]).count();
                if (feedback_dt_seconds > 0.0) {
                    state.estimated_actual_velocity[index] =
                        (feedback->position_rad -
                         state.previous_feedback[index]) /
                        feedback_dt_seconds;
                }
            }

            if (!state.feedback_initialized[index] ||
                feedback->received_at >
                    state.previous_feedback_at[index]) {
                state.previous_feedback[index] =
                    feedback->position_rad;
                state.previous_feedback_at[index] =
                    feedback->received_at;
                state.feedback_initialized[index] = true;
            }

            joint_sample.actual_velocity_rad_s =
                operation_feedback_fresh
                ? feedback->velocity_rad_s
                : state.estimated_actual_velocity[index];
            joint_sample.position_error_rad =
                target[index] - feedback->position_rad;
            joint_sample.estimated_p_torque_nm =
                joint_sample.kp * joint_sample.position_error_rad;
            joint_sample.estimated_d_torque_nm =
                joint_sample.kd *
                (joint_sample.sent_velocity_rad_s -
                 joint_sample.actual_velocity_rad_s);
            joint_sample.estimated_control_torque_nm =
                joint_sample.estimated_p_torque_nm +
                joint_sample.estimated_d_torque_nm +
                joint_sample.sent_feedforward_torque_nm;
        } else {
            joint_sample.actual_position_rad = nan;
            joint_sample.actual_velocity_rad_s = nan;
            joint_sample.position_error_rad = nan;
            joint_sample.estimated_p_torque_nm = nan;
            joint_sample.estimated_d_torque_nm = nan;
            joint_sample.estimated_control_torque_nm = nan;
            joint_sample.feedback_age_ms = nan;
            joint_sample.operation_feedback_age_ms = nan;
            joint_sample.measured_torque_nm = nan;
            joint_sample.motor_temperature_celsius = nan;
        }

        sample.joints[index] = joint_sample;
    }

    logger.record(std::move(sample));
}

SourceResult runPhase(
    const char* phase_name,
    raven_control::hal::MotorDriver& driver,
    const raven_control::config::MotorRuntimeConfig& config,
    const JointBindings& bindings,
    const JointPositions& start,
    const JointPositions& goal,
    std::chrono::milliseconds duration,
    raven_control::logging::MotionLogger& logger,
    DiagnosticState& diagnostic_state,
    GravityControlState& gravity,
    JointPositions& current)
{
    const auto phase_start = std::chrono::steady_clock::now();
    const auto phase_end = phase_start + duration;
    auto next_cycle = phase_start;
    auto next_request = phase_start;
    auto next_status = phase_start;

    while (true) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= phase_end)
            break;
        if (abortKeyPressed(gravity))
            return SourceResult::Stopped;

        if (now >= next_request) {
            if (!driver.requestMechanicalPositions()) {
                throw std::runtime_error(
                    "Failed to request position feedback");
            }
            do {
                next_request += config.position_request_period;
            } while (next_request <= now);
        }
        (void)driver.poll();
        if (driver.faultLatched())
            throw std::runtime_error(driver.faultReason());

        const double u =
            std::chrono::duration<double>(now - phase_start).count() /
            std::chrono::duration<double>(duration).count();
        const double blend = quinticSmoothstep(u);
        const double blend_rate =
            quinticSmoothstepDerivative(u) /
            std::chrono::duration<double>(duration).count();
        JointPositions target{};
        JointPositions target_velocity{};
        for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
            const double displacement = goal[index] - start[index];
            target[index] =
                start[index] + blend * displacement;
            target_velocity[index] = blend_rate * displacement;
        }
        const CommandDispatch dispatch = sendTargets(
            bindings,
            target,
            target_velocity,
            gravity);
        recordDiagnosticSample(
            logger,
            diagnostic_state,
            phase_name,
            next_cycle,
            now,
            config,
            bindings,
            driver,
            target,
            target_velocity,
            dispatch.feedforward_torque_nm,
            dispatch.gravity);

        if (dispatch.feedback_hold)
            return SourceResult::FeedbackHold;
        current = target;

        if (now >= next_status) {
            printStatus(phase_name, driver, target, gravity);
            next_status = now + std::chrono::milliseconds(100);
        }

        next_cycle += config.control_period;
        std::this_thread::sleep_until(next_cycle);
    }
    return SourceResult::Complete;
}

SourceResult holdPose(
    const char* phase_name,
    raven_control::hal::MotorDriver& driver,
    const raven_control::config::MotorRuntimeConfig& config,
    const JointBindings& bindings,
    const JointPositions& pose,
    raven_control::logging::MotionLogger& logger,
    DiagnosticState& diagnostic_state,
    GravityControlState& gravity,
    JointPositions& current)
{
    return runPhase(
        phase_name,
        driver,
        config,
        bindings,
        pose,
        pose,
        POSE_HOLD_DURATION,
        logger,
        diagnostic_state,
        gravity,
        current);
}


}  // namespace

std::array<CoordinatedPose, 3> makeCoordinatedPlan(const JointPositions& home)
{
    return {{
        {"Pose A", offsetPose(home, POSE_A_OFFSET_DEG)},
        {"Pose B", offsetPose(home, POSE_B_OFFSET_DEG)},
        {"Home", offsetPose(home, HOME_OFFSET_DEG)},
    }};
}

SourceResult playCoordinated(SourceContext& context, JointVector& current)
{
    const auto home = current;
    const auto plan = makeCoordinatedPlan(home);
    try {
        validatePlan(current, plan, context.bindings, context.limits);
    } catch (const std::runtime_error& error) {
        std::cerr << "\nCoordinated motion rejected: " << error.what() << '\n';
        return SourceResult::Rejected;
    }
    printPlan(current, plan);
    logging::MotionLogger logger({JOINT_NAMES[0], JOINT_NAMES[1], JOINT_NAMES[2]},
                                  DIAGNOSTIC_RESERVE_SAMPLES);
    DiagnosticState diagnostic;
    GravityControlState gravity{context.pipeline, context};
    auto result = SourceResult::Complete;
    for (const CoordinatedPose& pose : plan) {
        const auto start = current;
        result = runPhase(pose.name, context.driver, context.config, context.bindings,
                          start, pose.target_rad, TRANSITION_DURATION, logger, diagnostic, gravity, current);
        if (result != SourceResult::Complete)
            break;
        result = holdPose(pose.name, context.driver, context.config, context.bindings,
                          pose.target_rad, logger, diagnostic, gravity, current);
        if (result != SourceResult::Complete)
            break;
    }
    if (result == SourceResult::Complete) {
        if (sendTargets(context.bindings, home, {}, gravity).feedback_hold)
            result = SourceResult::FeedbackHold;
        else
            current = home;
    }
    if (logger.sampleCount() > 0)
        context.logs.push_back({"coordinated_motion", std::move(logger)});
    return result;
}

}  // namespace raven_control::app
