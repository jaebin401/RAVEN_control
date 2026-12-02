#include "raven_control/app/multi_control.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace raven_control::app {
namespace {

// Ported from apps/debug/position_control_multi.cpp.
constexpr double PI = 3.14159265358979323846;
constexpr double STEP_DEG = 1.0;
constexpr double MAX_COMMAND_ACCELERATION_RAD_S2 = 3.0;
constexpr double POSITION_RESPONSE_GAIN_PER_S = 8.0;
constexpr double POSITION_SETTLE_TOLERANCE_RAD = 1.74532925199e-4;
constexpr double VELOCITY_SETTLE_TOLERANCE_RAD_S = 5.0e-3;

struct JointSpec {
    const char* name;
    char positive_key;
    char negative_key;
};

constexpr std::array<JointSpec, 3> JOINTS{{
    {"shoulder_Joint", 'w', 's'},
    {"upperArm_Joint", 'd', 'e'},
    {"foreArm_Joint", 'r', 'f'},
}};

struct SmoothedCommand {
    double position_rad = 0.0;
    double velocity_rad_s = 0.0;
};

double moveToward(
    double current,
    double target,
    double max_delta)
{
    return current + std::clamp(
        target - current,
        -max_delta,
        max_delta);
}

SmoothedCommand advanceSmoothedCommand(
    double current_position_rad,
    double current_velocity_rad_s,
    double target_position_rad,
    double max_velocity_rad_s,
    double control_period_seconds)
{
    const double position_error_rad =
        target_position_rad - current_position_rad;
    const double max_velocity_change_rad_s =
        MAX_COMMAND_ACCELERATION_RAD_S2 *
        control_period_seconds;

    if (std::abs(position_error_rad) <=
            POSITION_SETTLE_TOLERANCE_RAD &&
        std::abs(current_velocity_rad_s) <=
            VELOCITY_SETTLE_TOLERANCE_RAD_S) {
        return {target_position_rad, 0.0};
    }

    // Slow down continuously as the command approaches its target, while
    // retaining the configured maximum slew rate. Limiting the velocity
    // change on each cycle avoids the instantaneous velocity step that
    // occurred on every key press with the previous position-only limiter.
    const double desired_velocity_rad_s = std::clamp(
        POSITION_RESPONSE_GAIN_PER_S * position_error_rad,
        -max_velocity_rad_s,
        max_velocity_rad_s);
    const double next_velocity_rad_s = moveToward(
        current_velocity_rad_s,
        desired_velocity_rad_s,
        max_velocity_change_rad_s);
    const double next_position_rad =
        current_position_rad +
        0.5 * (current_velocity_rad_s + next_velocity_rad_s) *
            control_period_seconds;

    return {next_position_rad, next_velocity_rad_s};
}

}  // namespace

double radiansToDegrees(double radians)
{
    return radians * 180.0 / PI;
}

double degreesToRadians(double degrees)
{
    return degrees * PI / 180.0;
}

JointBindings bindConfiguredJoints(
    const raven_control::config::MotorRuntimeConfig& config)
{
    if (config.joints.size() != JOINTS.size()) {
        throw std::runtime_error(
            "position_control_multi requires exactly three joints");
    }

    JointBindings bindings{};
    for (std::size_t index = 0; index < JOINTS.size(); ++index) {
        bindings[index] = config.findJoint(JOINTS[index].name);
        if (bindings[index] == nullptr) {
            throw std::runtime_error(
                "Motor config is missing joint '" +
                std::string(JOINTS[index].name) + "'");
        }
    }
    return bindings;
}

std::vector<raven_control::hal::JointMotorConfig> motorMap(
    const JointBindings& bindings)
{
    std::vector<raven_control::hal::JointMotorConfig> result;
    result.reserve(JOINTS.size());
    for (const auto* joint : bindings) {
        result.push_back({
            joint->joint_name,
            joint->motor_id,
            joint->position_sign,
            joint->joint_zero_at_motor_rad,
            joint->joint_to_motor_ratio,
        });
    }
    return result;
}

void initializeControlStates(
    const raven_control::config::MotorRuntimeConfig& config,
    const JointBindings& bindings,
    std::array<ControlState, JOINTS.size()>& states)
{
    for (std::size_t index = 0; index < JOINTS.size(); ++index) {
        states[index].kp.store(
            raven_control::config::effectivePositionKp(
                config, bindings[index]->position_control.kp));
        states[index].kd.store(
            raven_control::config::effectivePositionKd(
                config, bindings[index]->position_control.kd));
        states[index].max_slew_rate_rad_s =
            bindings[index]->
                position_control.max_slew_rate_rad_s;
    }
}

void printStatus(
    raven_control::hal::MotorDriver& driver,
    const JointBindings& bindings,
    const std::array<ControlState, JOINTS.size()>& states,
    const control::MitCommandPipeline* feedforward)
{
    std::cout << "\r\033[K[KEY] ";
    if (driver.feedbackHoldLatched())
        std::cout << "\033[33mFEEDBACK HOLD\033[0m | ";
    for (std::size_t index = 0; index < JOINTS.size(); ++index) {
        const auto feedback = driver.feedback(JOINTS[index].name);
        const double actual_deg =
            feedback && feedback->valid
            ? radiansToDegrees(feedback->position_rad)
            : 0.0;

        std::cout
            << "ID:"
            << static_cast<int>(bindings[index]->motor_id)
            << (driver.isEnabled()
                    ? " \033[32mON \033[0m"
                    : " \033[31mOFF\033[0m")
            << " T:" << std::fixed << std::setprecision(1)
            << std::setw(6)
            << radiansToDegrees(states[index].target_rad.load())
            << " A:" << std::setw(6) << actual_deg << " | ";
    }
    if (feedforward) {
        const auto& gravity = feedforward->lastGravityResult();
        const auto& torque = feedforward->lastAppliedFeedforwardTorque();
        std::cout << "FF G:" << (feedforward->gravityEnabled() ? "ON" : "OFF")
                  << (feedforward->gravityConfig().dry_run ? "/DRY" : "/LIVE")
                  << " FF input:" << (gravity.input_valid ? "OK" :
                     feedforward->gravityEnabled() ? "WAIT" : "-")
                  << " ramp:" << std::setprecision(0) << 100.0 * gravity.ramp_factor
                  << "% FF(last full send, Nm): " << std::setprecision(3)
                  << torque[0] << '/' << torque[1] << '/' << torque[2];
    }
    std::cout << std::flush;
}

bool parseTargets(
    const std::string& line,
    std::array<double, JOINTS.size()>& targets_deg)
{
    std::istringstream input(line);
    for (double& target : targets_deg) {
        if (!(input >> target) || !std::isfinite(target))
            return false;
    }
    input >> std::ws;
    return input.eof();
}

void adjustTarget(
    std::array<ControlState, JOINTS.size()>& states,
    char key)
{
    const double step_rad = degreesToRadians(STEP_DEG);
    for (std::size_t index = 0; index < JOINTS.size(); ++index) {
        if (key == JOINTS[index].positive_key) {
            states[index].target_rad.store(
                states[index].target_rad.load() + step_rad);
            return;
        }
        if (key == JOINTS[index].negative_key) {
            states[index].target_rad.store(
                states[index].target_rad.load() - step_rad);
            return;
        }
    }
}

void sendMultiControl(control::MitCommandPipeline& pipeline, const config::MotorRuntimeConfig& config,
                      ControlStates& states, Clock::time_point now)
{
    const double control_period_seconds = std::chrono::duration<double>(config.control_period).count();
    control::MitCommandPipeline::Commands commands{};
    for (std::size_t index = 0;
         index < JOINTS.size();
         ++index) {
        const double target =
            states[index].target_rad.load();
        const double current =
            states[index].setpoint_rad.load();
        const double current_velocity_rad_s =
            states[index].setpoint_velocity_rad_s.load();
        const SmoothedCommand command =
            advanceSmoothedCommand(
                current,
                current_velocity_rad_s,
                target,
                states[index].max_slew_rate_rad_s,
                control_period_seconds);
        states[index].setpoint_rad.store(
            command.position_rad);
        states[index].setpoint_velocity_rad_s.store(
            command.velocity_rad_s);

        commands[index].target_position_rad = command.position_rad;
        commands[index].target_velocity_rad_s = command.velocity_rad_s;
        commands[index].kp = states[index].kp.load();
        commands[index].kd = states[index].kd.load();
    }

    const auto result = pipeline.send(commands, now);
    if (!result.all_sent && !result.feedback_hold)
        throw std::runtime_error("MIT pipeline failure: " + result.error);
}

std::optional<JointVector> readPositions(hal::MotorDriver& driver, hal::MotorFeedbackSource source,
                                         Clock::duration timeout, Clock::time_point now)
{
    JointVector result{};
    for (std::size_t i = 0; i < JOINT_NAMES.size(); ++i) {
        const auto feedback = driver.feedback(JOINT_NAMES[i]);
        if (!feedback || !feedback->valid || feedback->source != source)
            return std::nullopt;
        const auto stamp = source == hal::MotorFeedbackSource::Operation
            ? feedback->operation_received_at : feedback->received_at;
        if ((source == hal::MotorFeedbackSource::Operation && !feedback->operation_feedback_valid) ||
            stamp == Clock::time_point{} || now < stamp || now - stamp > timeout)
            return std::nullopt;
        result[i] = feedback->position_rad;
    }
    return result;
}

void seedTargets(ControlStates& states, const JointVector& pose)
{
    for (std::size_t i = 0; i < states.size(); ++i) {
        states[i].target_rad.store(pose[i]);
        states[i].setpoint_rad.store(pose[i]);
        states[i].setpoint_velocity_rad_s.store(0.0);
    }
}

JointVector setpoint(const ControlStates& states)
{
    JointVector result{};
    for (std::size_t i = 0; i < states.size(); ++i)
        result[i] = states[i].setpoint_rad.load();
    return result;
}

void requestInitialFeedback(hal::MotorDriver& driver, Clock::duration timeout, ControlStates& states)
{
    if (!driver.requestMechanicalPositions())
        throw std::runtime_error("Failed to request initial position feedback");
    const auto deadline = Clock::now() + std::max(
        Clock::duration(std::chrono::milliseconds(500)), timeout * 2);
    while (!driver.allFeedbackValid() && Clock::now() < deadline) {
        (void)driver.poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    const auto pose = readPositions(driver, hal::MotorFeedbackSource::MechanicalPosition, timeout, Clock::now());
    if (!pose)
        throw std::runtime_error("Fresh Type 17 feedback was not received at startup");
    seedTargets(states, *pose);
}

void refreshFeedback(hal::MotorDriver& driver, const config::MotorRuntimeConfig& config,
                     Clock::time_point now, Clock::time_point& next_position_request)
{
    if (now >= next_position_request) {
        if (!driver.requestMechanicalPositions())
            throw std::runtime_error("Failed to request position feedback");
        do {
            next_position_request += config.position_request_period;
        } while (next_position_request <= now);
    }
    (void)driver.poll();
    if (driver.faultLatched())
        throw std::runtime_error(driver.faultReason());
}

void toggleGravity(control::MitCommandPipeline& pipeline)
{
    const bool enabled = !pipeline.gravityEnabled();
    pipeline.setGravityEnabled(enabled, Clock::now());
    std::cout << "\nGravity compensation " << (enabled ? "ON" : "OFF")
              << (pipeline.gravityConfig().dry_run ? " [DRY-RUN]" : "")
              << " (configured ramp and limits apply)\n";
}

bool selectPoweredMode(Mode requested, Mode& current, hal::MotorDriver& driver,
                       control::MitCommandPipeline& pipeline, config::MotorRuntimeConfig& config,
                       const JointBindings& bindings, ControlStates& states)
{
    if (requested == Mode::Off || requested == current)
        return false;
    if (driver.feedbackHoldLatched()) {
        std::cerr << "\nFEEDBACK HOLD: stop the motors before switching mode.\n";
        return false;
    }
    const bool starting = current == Mode::Off;
    if (starting || requested == Mode::Position) {
        const auto source = starting ? hal::MotorFeedbackSource::MechanicalPosition :
                                       hal::MotorFeedbackSource::Operation;
        const auto pose = readPositions(driver, source, config.feedback_timeout, Clock::now());
        if (!pose) {
            std::cerr << "\nFresh " << (starting ? "Type 17" : "Type 2")
                      << " feedback is unavailable\n";
            return false;
        }
        seedTargets(states, *pose);
    } else {
        seedTargets(states, setpoint(states));
    }

    if (starting) {
        pipeline.reset(Clock::now());
        const auto result = driver.enableAll();
        if (result != hal::MotorCommandResult::Sent) {
            std::cerr << "\nEnable rejected: " << hal::toString(result) << '\n';
            return false;
        }
    }
    config.position_control_enabled = requested == Mode::Position;
    initializeControlStates(config, bindings, states);
    current = requested;
    if (current == Mode::Feedforward)
        explainFeedforwardSettings(pipeline.gravityConfig(), pipeline.gravityEnabled());
    return true;
}

void explainFeedforwardSettings(const config::GravityCompensationConfig& config, bool enabled)
{
    std::cout << "\nGravity settings: scale=" << config.scale
              << " ramp=" << config.ramp_duration.count() << " ms"
              << " limits (Nm)=" << config.max_joint_torque_nm[0] << '/'
              << config.max_joint_torque_nm[1] << '/' << config.max_joint_torque_nm[2] << '\n';
    if (!enabled)
        std::cout << "\nGravity compensation disabled. No gravity torque. Support the arm.\n";
    if (config.dry_run)
        std::cout << "\ndry_run is true. No gravity torque. Support the arm.\n";
    if (config.scale == 0)
        std::cout << "\nGravity scale is zero. No gravity torque. Support the arm.\n";
    for (std::size_t i = 0; i < JOINT_NAMES.size(); ++i)
        if (config.max_joint_torque_nm[i] == 0)
            std::cout << "\n" << JOINT_NAMES[i] << ": gravity torque limit is zero.\n";
}

}  // namespace raven_control::app
