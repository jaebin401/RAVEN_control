#pragma once

#include "raven_control/control/mit_command_pipeline.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <optional>
#include <string>
#include <vector>

namespace raven_control::app {

using Clock = std::chrono::steady_clock;
using JointVector = dynamics::JointVector;
inline constexpr std::array<const char*, 3> JOINT_NAMES{
    "shoulder_Joint", "upperArm_Joint", "foreArm_Joint"};
using JointBindings = std::array<const config::JointMotorRuntimeConfig*, JOINT_NAMES.size()>;

struct ControlState {
    std::atomic<double> target_rad{0.0};
    std::atomic<double> setpoint_rad{0.0};
    std::atomic<double> setpoint_velocity_rad_s{0.0};
    std::atomic<double> kp{0.0};
    std::atomic<double> kd{0.0};
    double max_slew_rate_rad_s = 0.0;
};
using ControlStates = std::array<ControlState, JOINT_NAMES.size()>;

JointBindings bindConfiguredJoints(const config::MotorRuntimeConfig& config);
std::vector<hal::JointMotorConfig> motorMap(const JointBindings& bindings);
void initializeControlStates(const config::MotorRuntimeConfig& config, const JointBindings& bindings,
                             ControlStates& states);
std::optional<JointVector> readPositions(hal::MotorDriver& driver, hal::MotorFeedbackSource source,
                                         Clock::duration timeout, Clock::time_point now);
void seedTargets(ControlStates& states, const JointVector& pose);
JointVector setpoint(const ControlStates& states);
void printStatus(hal::MotorDriver& driver, const JointBindings& bindings, const ControlStates& states,
                 const control::MitCommandPipeline* feedforward = nullptr);
void requestInitialFeedback(hal::MotorDriver& driver, Clock::duration timeout, ControlStates& states);
void refreshFeedback(hal::MotorDriver& driver, const config::MotorRuntimeConfig& config,
                     Clock::time_point now, Clock::time_point& next_position_request);
void sendMultiControl(control::MitCommandPipeline& pipeline, const config::MotorRuntimeConfig& config,
                      ControlStates& states, Clock::time_point now);
double radiansToDegrees(double radians);
double degreesToRadians(double degrees);
bool parseTargets(const std::string& line, JointVector& targets_deg);
void adjustTarget(ControlStates& states, char key);
void toggleGravity(control::MitCommandPipeline& pipeline);
enum class Mode { Off, Feedforward, Position };
bool selectPoweredMode(Mode requested, Mode& current, hal::MotorDriver& driver,
                       control::MitCommandPipeline& pipeline, config::MotorRuntimeConfig& config,
                       const JointBindings& bindings, ControlStates& states);
void explainFeedforwardSettings(const config::GravityCompensationConfig& config, bool enabled);

}  // namespace raven_control::app
