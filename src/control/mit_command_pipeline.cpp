#include "raven_control/control/mit_command_pipeline.hpp"

#include "raven_control/hal/mit_torque_codec.hpp"
#include "raven_control/hal/rs02_operation_feedback.hpp"

#include <cmath>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace raven_control::control {
namespace {

bool finite(const JointMitCommand& command)
{
    return std::isfinite(command.target_position_rad) &&
           std::isfinite(command.target_velocity_rad_s) &&
           std::isfinite(command.kp) &&
           std::isfinite(command.kd) &&
           std::isfinite(command.application_feedforward_torque_nm);
}

}  // namespace

MitCommandPipeline::MitCommandPipeline(
    hal::MotorDriver& driver,
    std::unique_ptr<dynamics::GravityModel> gravity_model,
    const config::MotorRuntimeConfig& config,
    JointNames joint_names)
    : driver_(driver),
      gravity_(std::move(gravity_model), config.gravity_compensation),
      config_(config),
      joint_names_(std::move(joint_names))
{
    std::unordered_map<std::string, bool> seen;
    for (const auto& joint_name : joint_names_) {
        if (joint_name.empty() || config_.findJoint(joint_name) == nullptr) {
            throw std::invalid_argument(
                "MIT pipeline joint is missing from motor config: " +
                joint_name);
        }
        if (!seen.emplace(joint_name, true).second) {
            throw std::invalid_argument(
                "MIT pipeline joint names must be unique");
        }
    }
}

void MitCommandPipeline::reset(
    std::chrono::steady_clock::time_point now) noexcept
{
    gravity_.reset(now);
    last_gravity_result_ = {};
    last_applied_feedforward_torque_nm_ = {};
}

void MitCommandPipeline::setGravityEnabled(
    bool enabled,
    std::chrono::steady_clock::time_point now) noexcept
{
    gravity_.setEnabled(enabled, now);
}

bool MitCommandPipeline::gravityEnabled() const noexcept
{
    return gravity_.enabled();
}

double MitCommandPipeline::gravityRampFactor() const noexcept
{
    return gravity_.rampFactor();
}

const config::GravityCompensationConfig&
MitCommandPipeline::gravityConfig() const noexcept
{
    return gravity_.config();
}

const GravityFeedforwardResult&
MitCommandPipeline::lastGravityResult() const noexcept
{
    return last_gravity_result_;
}

const dynamics::JointVector&
MitCommandPipeline::lastAppliedFeedforwardTorque() const noexcept
{
    return last_applied_feedforward_torque_nm_;
}

bool MitCommandPipeline::prepareFeedforward(
    const Commands& commands,
    std::chrono::steady_clock::time_point now,
    MitCommandPipelineResult& result,
    dynamics::JointVector& requested_feedforward_torque_nm)
{
    dynamics::JointVector positions{};
    bool feedback_fresh = true;

    for (std::size_t index = 0; index < joint_names_.size(); ++index) {
        const auto feedback = driver_.feedback(joint_names_[index]);
        if (!feedback || !feedback->valid ||
            !feedback->operation_feedback_valid ||
            feedback->operation_received_at ==
                std::chrono::steady_clock::time_point{} ||
            now < feedback->operation_received_at ||
            now - feedback->operation_received_at >
                config_.feedback_timeout) {
            feedback_fresh = false;
            break;
        }
        positions[index] = feedback->position_rad;
    }

    result.gravity = gravity_.compute(positions, feedback_fresh, now);
    last_gravity_result_ = result.gravity;

    for (std::size_t index = 0; index < commands.size(); ++index) {
        if (!finite(commands[index])) {
            result.error = "Non-finite MIT command for '" +
                joint_names_[index] + "'";
            return false;
        }
        if (result.gravity.torque_clamped[index]) {
            result.error = "Gravity torque reached configured limit for '" +
                joint_names_[index] + "'";
            return false;
        }

        requested_feedforward_torque_nm[index] =
            result.gravity.commanded_torque_nm[index] +
            commands[index].application_feedforward_torque_nm;
        if (!std::isfinite(requested_feedforward_torque_nm[index])) {
            result.error = "Non-finite combined feedforward torque for '" +
                joint_names_[index] + "'";
            return false;
        }

        const auto* joint = config_.findJoint(joint_names_[index]);
        const double motor_torque = hal::jointToMotorTorque(
            joint->position_sign,
            joint->joint_to_motor_ratio,
            requested_feedforward_torque_nm[index]);
        if (std::abs(motor_torque) >
            hal::RS02_OPERATION_MAX_TORQUE_NM) {
            result.error = "Combined feedforward torque exceeds RS02 range for '" +
                joint_names_[index] + "'";
            return false;
        }
    }

    return true;
}

MitCommandPipelineResult MitCommandPipeline::send(
    const Commands& commands,
    std::chrono::steady_clock::time_point now)
{
    MitCommandPipelineResult result;
    result.motor_results.fill(hal::MotorCommandResult::NotAttempted);
    bool holding = driver_.feedbackHoldLatched();
    dynamics::JointVector requested_torque_nm{};
    if (!holding &&
        !prepareFeedforward(commands, now, result, requested_torque_nm)) {
        return result;
    }

    for (std::size_t index = 0; index < commands.size(); ++index) {
        const auto& command = commands[index];
        double transmitted_torque_nm = 0.0;
        const auto motor_result = holding
            ? driver_.sendFeedbackHold(joint_names_[index], &transmitted_torque_nm)
            : driver_.sendMitCommand(
                joint_names_[index],
                command.target_position_rad,
                command.target_velocity_rad_s,
                config::effectivePositionKp(config_, command.kp),
                config::effectivePositionKd(config_, command.kd),
                requested_torque_nm[index],
                &transmitted_torque_nm);
        result.motor_results[index] = motor_result;

        switch (motor_result) {
        case hal::MotorCommandResult::TargetClamped:
            result.target_clamped = true;
            break;
        case hal::MotorCommandResult::FeedbackHold:
            holding = true;
            break;
        case hal::MotorCommandResult::Sent:
            break;
        default:
            result.error = "MIT command failed for '" +
                joint_names_[index] + "': " + hal::toString(motor_result);
            return result;
        }
        result.transmitted[index] = true;
        result.final_feedforward_torque_nm[index] = transmitted_torque_nm;
        last_applied_feedforward_torque_nm_[index] = transmitted_torque_nm;
    }

    result.feedback_hold = holding;
    result.all_sent = !holding;
    return result;
}

}  // namespace raven_control::control
