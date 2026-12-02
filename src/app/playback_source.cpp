#include "raven_control/app/quintic.hpp"
#include "raven_control/app/terminal.hpp"
#include "raven_control/logging/motion_logger.hpp"

#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <utility>

namespace raven_control::app {
void validateFixedPlan(const MotionScript&, const JointBindings&, const safety::JointLimiterMap&);
double safeStartupDuration(const JointVector&, double, const JointBindings&);

std::optional<char> SourceContext::readMotionKey()
{
    if (next_mode)
        return std::nullopt;
    if (stop_requested) {
        next_mode = 'X';
        return 'Q';
    }
    if (!keyAvailable())
        return std::nullopt;
    const auto key = readKey();
    if (!key || *key == '1' || *key == '2' || *key == '3' || *key == 'X' || *key == 'x') {
        next_mode = key.value_or('X');
        return 'Q';
    }
    return key;
}

namespace {

struct CommandDispatch {
    bool feedback_hold = false;
    JointVector feedforward_torque_nm{};
    raven_control::control::GravityFeedforwardResult gravity;
};

enum class RunResult {
    Completed,
    StopRequested,
    FeedbackHold,
};

constexpr std::size_t DIAGNOSTIC_RESERVE_SAMPLES = 30000;
std::array<std::string, JOINT_NAMES.size()> diagnosticJointNames()
{
    std::array<std::string, JOINT_NAMES.size()> result{};
    for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index)
        result[index] = JOINT_NAMES[index];
    return result;
}

std::string logPrefix(const std::string& session_name)
{
    std::string result = "teach_and_play_";
    for (const char character : session_name) {
        if ((character >= 'a' && character <= 'z') ||
            (character >= 'A' && character <= 'Z') ||
            (character >= '0' && character <= '9') ||
            character == '_' || character == '-') {
            result.push_back(character);
        } else {
            result.push_back('_');
        }
    }
    return result;
}

class PlaybackRuntime {
public:
    PlaybackRuntime(SourceContext& context, logging::MotionLogger& logger, bool scripted)
        : driver_(context.driver), config_(context.config), bindings_(context.bindings),
          limiters_(context.limits), logger_(logger), command_pipeline_(context.pipeline),
          context_(context), scripted_(scripted), next_bus_voltage_request_(Clock::now())
    {
    }

    RunResult driveSegment(
        const std::string& phase_name,
        const QuinticSegment& segment,
        bool accept_stop_request,
        double controlled_stop_seconds,
        JointVector& final_pose)
    {
        const auto started_at = std::chrono::steady_clock::now();
        auto next_cycle = started_at;
        auto next_status = started_at;
        bool stop_at_segment_end = false;

        while (true) {
            const auto now = std::chrono::steady_clock::now();
            const double elapsed =
                std::chrono::duration<double>(now - started_at).count();
            if (elapsed >= segment.duration_seconds)
                break;

            if (pollMotionInput() && accept_stop_request) {
                const TrajectorySample current = segment.sample(elapsed);
                const QuinticSegment braking = makeControlledStopSegment(
                    current, controlled_stop_seconds);
                std::string reason;
                if (segmentIsSafe(braking, bindings_, limiters_, &reason)) {
                    std::cout
                        << "\nStop requested. Controlled deceleration "
                        << "started.\n";
                    const RunResult braking_result = driveSegment(
                        "Controlled Stop",
                        braking,
                        false,
                        controlled_stop_seconds,
                        final_pose);
                    return braking_result == RunResult::FeedbackHold
                        ? RunResult::FeedbackHold
                        : RunResult::StopRequested;
                }
                std::cout
                    << "\nThe controlled-stop envelope is unsafe ("
                    << reason << "). Finishing this quintic segment before "
                    << "holding.\n";
                stop_at_segment_end = true;
            }

            pollDriver(now);
            const TrajectorySample target = segment.sample(elapsed);
            const CommandDispatch dispatch = sendTargets(
                target.position, target.velocity);
            recordSample(
                phase_name,
                next_cycle,
                now,
                target.position,
                target.velocity,
                dispatch.feedforward_torque_nm,
                dispatch.gravity);
            if (dispatch.feedback_hold)
                return RunResult::FeedbackHold;
            final_pose = target.position;
            if (now >= next_status) {
                printStatus(phase_name, target.position);
                next_status = now + std::chrono::milliseconds(100);
            }
            next_cycle += config_.control_period;
            std::this_thread::sleep_until(next_cycle);
        }

        const TrajectorySample goal = segment.sample(segment.duration_seconds);
        const CommandDispatch dispatch = sendTargets(
            goal.position, goal.velocity);
        if (dispatch.feedback_hold)
            return RunResult::FeedbackHold;
        final_pose = goal.position;
        return stop_at_segment_end
            ? RunResult::StopRequested
            : RunResult::Completed;
    }

    RunResult holdPoseFor(
        const std::string& phase_name,
        const JointVector& pose,
        double hold_seconds,
        double controlled_stop_seconds,
        JointVector& final_pose)
    {
        if (hold_seconds <= 0.0) {
            final_pose = pose;
            return RunResult::Completed;
        }
        return driveSegment(
            phase_name,
            makeRestToRestSegment(pose, pose, hold_seconds),
            true,
            controlled_stop_seconds,
            final_pose);
    }

private:
    void pollDriver(std::chrono::steady_clock::time_point now)
    {
        if (!scripted_ && now >= next_bus_voltage_request_) {
            if (!driver_.requestBusVoltages())
                throw std::runtime_error("Failed to request bus voltages");
            next_bus_voltage_request_ = now + std::chrono::seconds(1);
        }
        (void)driver_.poll();
        if (driver_.faultLatched())
            throw std::runtime_error(driver_.faultReason());
    }

    bool pollMotionInput()
    {
        const auto key = context_.readMotionKey();
        if (!key)
            return false;
        if (*key == 'q' || *key == 'Q')
            return true;
        if (*key == 'g' || *key == 'G') {
            app::toggleGravity(command_pipeline_);
        } else if (*key == ' ') {
            std::cout
                << "\nMotion is active. Press Q to stop smoothly first.\n";
        }
        return false;
    }

    CommandDispatch sendTargets(
        const JointVector& target,
        const JointVector& target_velocity)
    {
        CommandDispatch dispatch;
        raven_control::control::MitCommandPipeline::Commands commands{};
        for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
            commands[index].target_position_rad = target[index];
            commands[index].target_velocity_rad_s = target_velocity[index];
            commands[index].kp = bindings_[index]->position_control.kp;
            commands[index].kd = bindings_[index]->position_control.kd;
        }
        const auto result = command_pipeline_.send(
            commands, std::chrono::steady_clock::now());
        if (!result.all_sent && !result.feedback_hold)
            throw std::runtime_error("MIT pipeline failed: " + result.error);
        dispatch.feedback_hold = result.feedback_hold;
        dispatch.gravity = result.gravity;
        dispatch.feedforward_torque_nm = result.final_feedforward_torque_nm;
        return dispatch;
    }

    void recordSample(
        const std::string& phase,
        std::chrono::steady_clock::time_point scheduled_at,
        std::chrono::steady_clock::time_point actual_at,
        const JointVector& target,
        const JointVector& target_velocity,
        const JointVector& feedforward_torque,
        const raven_control::control::GravityFeedforwardResult& gravity)
    {
        const auto now = std::chrono::steady_clock::now();
        const double nan = std::numeric_limits<double>::quiet_NaN();
        raven_control::logging::MotionSample sample;
        sample.cycle_index = cycle_index_++;
        sample.phase = phase;
        sample.scheduled_at = scheduled_at;
        sample.actual_at = actual_at;
        sample.control_period =
            std::chrono::duration_cast<std::chrono::microseconds>(
                config_.control_period);
        for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
            auto& joint = sample.joints[index];
            joint.command_position_rad = target[index];
            joint.trajectory_velocity_rad_s = target_velocity[index];
            joint.sent_velocity_rad_s = target_velocity[index];
            joint.sent_feedforward_torque_nm = feedforward_torque[index];
            joint.raw_gravity_torque_nm =
                gravity.raw_gravity_torque_nm[index];
            joint.ramped_gravity_torque_nm =
                gravity.ramped_gravity_torque_nm[index];
            joint.limited_gravity_torque_nm =
                gravity.limited_gravity_torque_nm[index];
            joint.gravity_scale = gravity.scale;
            joint.gravity_ramp_factor = gravity.ramp_factor;
            joint.gravity_enabled = gravity.enabled;
            joint.gravity_dry_run = gravity.dry_run;
            joint.gravity_input_valid = gravity.input_valid;
            joint.gravity_torque_clamped = gravity.torque_clamped[index];
            joint.kp = raven_control::config::effectivePositionKp(
                config_, bindings_[index]->position_control.kp);
            joint.kd = raven_control::config::effectivePositionKd(
                config_, bindings_[index]->position_control.kd);
            const auto feedback = driver_.feedback(JOINT_NAMES[index]);
            if (!feedback || !feedback->valid) {
                joint.actual_position_rad = nan;
                joint.actual_velocity_rad_s = nan;
                joint.position_error_rad = nan;
                joint.measured_torque_nm = nan;
                joint.motor_temperature_celsius = nan;
                joint.bus_voltage_v = nan;
                joint.feedback_age_ms = nan;
                joint.operation_feedback_age_ms = nan;
                joint.bus_voltage_age_ms = nan;
                continue;
            }
            joint.feedback_valid = true;
            joint.actual_position_rad = feedback->position_rad;
            joint.position_error_rad =
                target[index] - feedback->position_rad;
            joint.feedback_age_ms =
                std::chrono::duration<double, std::milli>(
                    now - feedback->received_at).count();
            const bool operation_fresh =
                feedback->operation_feedback_valid &&
                now - feedback->operation_received_at <=
                    config_.feedback_timeout;
            joint.operation_feedback_valid = operation_fresh;
            if (operation_fresh) {
                joint.actual_velocity_rad_s = feedback->velocity_rad_s;
                joint.measured_torque_nm = feedback->torque_nm;
                joint.motor_temperature_celsius =
                    feedback->temperature_celsius;
                joint.motor_fault_flags = feedback->fault_flags;
                joint.motor_mode_state = feedback->mode_state;
                joint.operation_feedback_age_ms =
                    std::chrono::duration<double, std::milli>(
                        now - feedback->operation_received_at).count();
                joint.estimated_p_torque_nm =
                    joint.kp * joint.position_error_rad;
                joint.estimated_d_torque_nm =
                    joint.kd *
                    (target_velocity[index] - feedback->velocity_rad_s);
                joint.estimated_control_torque_nm =
                    joint.estimated_p_torque_nm +
                    joint.estimated_d_torque_nm +
                    feedforward_torque[index];
            } else {
                joint.actual_velocity_rad_s = nan;
                joint.measured_torque_nm = nan;
                joint.motor_temperature_celsius = nan;
                joint.operation_feedback_age_ms = nan;
                joint.estimated_p_torque_nm = nan;
                joint.estimated_d_torque_nm = nan;
                joint.estimated_control_torque_nm = nan;
            }
            joint.bus_voltage_valid = feedback->bus_voltage_valid;
            if (feedback->bus_voltage_valid) {
                joint.bus_voltage_v = feedback->bus_voltage_v;
                joint.bus_voltage_age_ms =
                    std::chrono::duration<double, std::milli>(
                        now - feedback->bus_voltage_received_at).count();
            } else {
                joint.bus_voltage_v = nan;
                joint.bus_voltage_age_ms = nan;
            }
        }
        logger_.record(std::move(sample));
    }

    void printStatus(
        const std::string& phase,
        const JointVector& target)
    {
        std::cout << "\r\033[K" << std::setw(18) << phase
                  << " | G:"
                  << (command_pipeline_.gravityEnabled() ? "ON " : "OFF")
                  << (command_pipeline_.gravityConfig().dry_run
                          ? "DRY " : "LIVE ")
                  << '(' << std::setw(3)
                  << static_cast<int>(
                         std::round(
                             command_pipeline_.gravityRampFactor() * 100.0))
                  << "%) | " << std::fixed << std::setprecision(1);
        for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
            const auto feedback = driver_.feedback(JOINT_NAMES[index]);
            const double actual = feedback && feedback->valid
                ? radiansToDegrees(feedback->position_rad)
                : 0.0;
            std::cout << "T:" << std::setw(6)
                      << radiansToDegrees(target[index])
                      << " A:" << std::setw(6) << actual;
            if (index + 1 < JOINT_NAMES.size())
                std::cout << " | ";
        }
        std::cout << std::flush;
    }

    raven_control::hal::MotorDriver& driver_;
    const raven_control::config::MotorRuntimeConfig& config_;
    const JointBindings& bindings_;
    const raven_control::safety::JointLimiterMap& limiters_;
    raven_control::logging::MotionLogger& logger_;
    control::MitCommandPipeline& command_pipeline_;
    SourceContext& context_;
    bool scripted_;
    std::uint64_t cycle_index_ = 0;
    std::chrono::steady_clock::time_point next_bus_voltage_request_{};
};


SourceResult resultOf(RunResult result)
{
    if (result == RunResult::FeedbackHold)
        return SourceResult::FeedbackHold;
    return result == RunResult::StopRequested ? SourceResult::Stopped : SourceResult::Complete;
}

}  // namespace

void saveSourceLogs(std::vector<SourceLog>& logs)
{
    for (const auto& log : logs) {
        try {
            const std::filesystem::path original = logging::makeTimestampedLogPath("logs", log.prefix);
            auto path = original;
            for (unsigned n = 2; std::filesystem::exists(path); ++n)
                path = original.parent_path() /
                    (original.stem().string() + "_" + std::to_string(n) + original.extension().string());
            log.logger.saveCsv(path.string());
            std::cout << "\nMotion log saved: " << path << " (" << log.logger.sampleCount() << " samples)\n";
        } catch (const std::exception& error) {
            std::cerr << "\nFailed to save motion log: " << error.what() << '\n';
        }
    }
    logs.clear();
}

SourceResult playTeach(SourceContext& context, const TeachSession& session, JointVector& current)
{
    std::vector<PlannedSegment> plan;
    try {
        plan = buildSafePlan(session, current, context.bindings, context.limits);
    } catch (const std::runtime_error& error) {
        std::cerr << "\nPlayback rejected: " << error.what() << '\n';
        return SourceResult::Rejected;
    }
    logging::MotionLogger logger(diagnosticJointNames(), DIAGNOSTIC_RESERVE_SAMPLES);
    PlaybackRuntime runtime(context, logger, false);
    RunResult result = RunResult::Completed;
    for (const PlannedSegment& segment : plan) {
        result = runtime.driveSegment(segment.name, segment.trajectory, true,
                                      session.controlled_stop_seconds, current);
        if (result != RunResult::Completed)
            break;
        result = runtime.holdPoseFor(segment.name + " Hold", current, segment.hold_seconds,
                                     session.controlled_stop_seconds, current);
        if (result != RunResult::Completed)
            break;
    }
    if (logger.sampleCount() > 0)
        context.logs.push_back({logPrefix(session.name), std::move(logger)});
    return resultOf(result);
}

SourceResult playScript(SourceContext& context, const MotionScript& script, JointVector& current)
{
    const JointVector zero_pose{};
    QuinticSegment startup;
    try {
        validateFixedPlan(script, context.bindings, context.limits);
        validatePose(current, "Captured start pose", context.limits, 0.0);
        startup = makeRestToRestSegment(current, zero_pose, safeStartupDuration(
            current, script.startup_transition_seconds, context.bindings));
        validateSegment(startup, "Move To Zero", context.bindings, context.limits);
        validateStopEnvelope(startup, script.controlled_stop_seconds, "Move To Zero",
                             context.bindings, context.limits);
    } catch (const std::runtime_error& error) {
        std::cerr << "\nScript rejected: " << error.what() << '\n';
        return SourceResult::Rejected;
    }
    logging::MotionLogger logger(diagnosticJointNames(), DIAGNOSTIC_RESERVE_SAMPLES);
    PlaybackRuntime runtime(context, logger, true);
    auto result = runtime.driveSegment("Move To Zero", startup, true,
                                       script.controlled_stop_seconds, current);
    if (result == RunResult::Completed)
        result = runtime.holdPoseFor("Zero Hold", zero_pose, script.startup_hold_seconds,
                                     script.controlled_stop_seconds, current);

    for (std::uint64_t cycle = 0; result == RunResult::Completed &&
         (script.repeat_mode == RepeatMode::Infinite || cycle < script.repeat_count); ++cycle) {
        for (const auto& phase : script.phases) {
            const auto segment = makeRestToRestSegment(current, phase.target_rad, phase.transition_seconds);
            result = runtime.driveSegment(phase.name, segment, true, script.controlled_stop_seconds, current);
            if (result != RunResult::Completed)
                break;
            result = runtime.holdPoseFor(phase.name + " Hold", current, phase.hold_seconds,
                                         script.controlled_stop_seconds, current);
            if (result != RunResult::Completed)
                break;
        }
    }
    if (logger.sampleCount() > 0) {
        auto prefix = logPrefix(script.name);
        prefix.replace(0, std::string("teach_and_play_").size(), "scripted_motion_");
        context.logs.push_back({std::move(prefix), std::move(logger)});
    }
    return resultOf(result);
}

}  // namespace raven_control::app
