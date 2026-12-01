#include "raven_control/runtime/motor_session.hpp"
#include "raven_control/hal/mit_torque_codec.hpp"
#include "raven_control/hal/rs02_operation_feedback.hpp"

#include <cmath>

#include <algorithm>
#include <stdexcept>
#include <utility>
#include <vector>

namespace raven_control::runtime {
namespace {

constexpr auto stop_interval = std::chrono::milliseconds{100};
constexpr unsigned max_stop_attempts = 5;
constexpr std::size_t receive_frames_per_cycle = 256;
constexpr auto voltage_interval = std::chrono::seconds{1};

std::vector<hal::JointMotorConfig> motorMap(const config::MotorRuntimeConfig& config)
{
    config.validate();
    if (config.joints.size() != joint_names.size())
        throw std::invalid_argument("P1 requires exactly three configured RAVEN joints");
    std::vector<hal::JointMotorConfig> motors;
    for (const auto* name : joint_names) {
        const auto* joint = config.findJoint(name);
        if (joint == nullptr)
            throw std::invalid_argument(std::string("Missing RAVEN joint: ") + name);
        motors.push_back({joint->joint_name, joint->motor_id, joint->position_sign,
                          joint->joint_zero_at_motor_rad, joint->joint_to_motor_ratio});
    }
    return motors;
}

bool onlyZeros(const hal::CanFrame& frame, std::size_t offset)
{
    return std::all_of(frame.data.begin() + offset, frame.data.end(),
                       [](auto byte) { return byte == 0; });
}

bool isReadFrame(const hal::CanFrame& frame, bool run_mode)
{
    const auto type = (frame.id >> 24) & 0x1F;
    if (type != 17 || frame.dlc != 8)
        return false;

    const auto parameter = std::uint16_t(frame.data[0]) |
        (std::uint16_t(frame.data[1]) << 8);
    return (parameter == 0x7019 || parameter == 0x701C || (run_mode && parameter == 0x7005)) &&
        onlyZeros(frame, 2);
}

}  // namespace

MotorSession::OffTransport::OffTransport(
    const config::MotorRuntimeConfig& config, const safety::JointLimiterMap& limits,
    hal::MotorDriver::Now now) : now_(std::move(now))
{
    const auto map = motorMap(config);
    for (std::size_t i = 0; i < axes_.size(); ++i) {
        const auto& motor = map[i];
        const auto& range = limits.at(motor.joint_name).config();
        axes_[i] = {motor.motor_id, motor.position_sign, motor.joint_zero_at_motor_rad,
                    motor.joint_to_motor_ratio, range.hard_min_rad, range.hard_max_rad};
    }
}

void MotorSession::OffTransport::beginEnable() noexcept
{
    enabled_sent_ = {};
    last_torque_ = {};
    last_position_ = {};
    last_position_requested_ = {};
    authorizing_enable_ = true;
    rejected_active_ = false;
    position_frame_rejected_ = false;
    position_limits_ = nullptr;
    allow_run_mode_ = false;
}

void MotorSession::OffTransport::permitMit(
    FloatPhase phase, const control::FloatCommands& commands) noexcept
{
    authorizing_enable_ = false;
    wire_phase_ = phase;
    permitted_ = commands;
    position_limits_ = nullptr;
}

void MotorSession::OffTransport::permitPosition(
    const std::array<control::PositionWirePermit, 3>& commands,
    const control::PositionLimits& limits) noexcept
{
    authorizing_enable_ = false;
    wire_phase_ = FloatPhase::Off;
    permitted_position_ = commands;
    position_limits_ = &limits;
    position_frame_rejected_ = false;
}

void MotorSession::OffTransport::disable() noexcept
{
    enabled_sent_ = {};
    wire_phase_ = FloatPhase::Off;
    position_limits_ = nullptr;
    authorizing_enable_ = false;
    allow_run_mode_ = false;
}

void MotorSession::OffTransport::attach(std::unique_ptr<hal::CanTransport> transport)
{
    if (!transport || transport_)
        throw std::logic_error("Invalid or already attached OFF transport");
    transport_ = std::move(transport);
}

bool MotorSession::OffTransport::send(const hal::CanFrame& frame)
{
    return sendDetailed(frame) == hal::CanSendResult::Sent;
}

hal::CanSendResult MotorSession::OffTransport::sendDetailed(const hal::CanFrame& frame)
{
    using Result = hal::CanSendResult;
    const auto reject = [&] {
        rejected_active_ |= std::any_of(enabled_sent_.begin(),enabled_sent_.end(),[](bool sent){ return sent; });
        return Result::Rejected;
    };
    const auto motor_id = frame.id & 0xFF;
    const auto axis = std::find_if(axes_.begin(), axes_.end(), [&](const auto& item) {
        return item.id == motor_id;
    });
    if (!transport_ || axis == axes_.end())
        return reject();
    const auto i = static_cast<std::size_t>(axis - axes_.begin());
    const auto type = (frame.id >> 24) & 0x1F;
    if (type == 4) {
        // A malformed stop still reaches the target, with the fault-clear
        // bit and all other data forced to zero.
        const hal::CanFrame stop{(4U << 24) | (0xFDU << 8) | motor_id, 8, {}};
        corrected_stop_ |= (frame.id != stop.id || frame.dlc != 8 || !onlyZeros(frame, 0));
        disable();
        const auto attempt = [&] {
            try {
                return transport_->sendDetailed(stop);
            } catch (...) {
                return Result::Error;
            }
        };
        auto result = attempt();
        if (result != Result::Sent)
            result = attempt();
        next_scheduled_stop_ = now_() + stop_interval;
        return result;
    }

    if (frame.id > 0x1FFFFFFF || frame.dlc != 8)
        return reject();
    const auto middle = static_cast<std::uint16_t>((frame.id >> 8) & 0xFFFF);
    if (type == 17 && middle == 0xFD && isReadFrame(frame, allow_run_mode_))
        return transport_->sendDetailed(frame);
    if (type == 3 && authorizing_enable_ && !enabled_sent_[i] &&
        middle == 0xFD && onlyZeros(frame, 0)) {
        enabled_sent_[i] = true;
        return transport_->sendDetailed(frame);
    }
    if (type != 1 || authorizing_enable_ ||
        !std::all_of(enabled_sent_.begin(), enabled_sent_.end(), [](bool sent) { return sent; }))
        return reject();
    if (position_limits_) {
        if (position_frame_rejected_ || axis->ratio != 1.0)
            return Result::Rejected;
        const auto actual = control::validatePositionFrame(frame,
            {axis->id, axis->sign, axis->zero}, position_limits_->axes[i], permitted_position_[i]);
        if (!actual) {
            position_frame_rejected_ = true;
            return Result::Rejected;
        }
        const auto result = transport_->sendDetailed(frame);
        if (result == Result::Sent) {
            last_torque_[i] = actual->feedforward_nm;
            last_kd_[i] = actual->kd_nm_s_rad;
            last_position_[i] = actual;
            last_position_requested_[i] = permitted_position_[i].expected;
        }
        return result;
    }
    const double position_range = 720.0 * radians_per_degree;
    const auto word = [&](int index) {
        return (static_cast<unsigned>(frame.data[index]) << 8) | frame.data[index+1];
    };
    const auto closestZero = [](unsigned value) { return value == 32767U || value == 32768U; };
    double pos = (word(0) / 32767.5 - 1.0) * position_range;
    pos = axis->sign * (pos - axis->zero) / axis->ratio;
    const double kd = word(6) * hal::RS02_OPERATION_MAX_KD / 65535.0;
    const double torque = axis->sign * axis->ratio * hal::decodeRs02Torque(middle);
    const auto& expected = permitted_[i];
    const double torque_lsb = axis->ratio * 2*hal::RS02_OPERATION_MAX_TORQUE_NM / 65535.0;
    const double kd_lsb = hal::RS02_OPERATION_MAX_KD / 65535.0;
    if (word(4) || !closestZero(word(2)) || kd > 3 || pos < axis->min || pos > axis->max ||
        std::abs(pos-expected.target_rad) > (2*position_range/65535)/axis->ratio + 1e-10 ||
        std::abs(torque) > config::float_absolute_torque_nm[i] ||
        std::abs(kd-expected.kd_nm_s_rad) > kd_lsb + 1e-10 ||
        std::abs(torque-expected.torque_nm) > torque_lsb + 1e-10)
        return reject();
    switch (wire_phase_) {
    case FloatPhase::Enabling:
    case FloatPhase::ZeroBeforeStop:
        if (word(6) != 0 || !closestZero(middle))
            return reject();
        break;
    case FloatPhase::Descent:
        if (kd != 3 || std::abs(torque) > std::abs(last_torque_[i]) + 1e-10 ||
            (expected.torque_nm == 0 && !closestZero(middle)))
            return reject();
        break;
    case FloatPhase::RampUp:
    case FloatPhase::RampDown:
    case FloatPhase::SupportCheck:
        if (kd != 3)
            return reject();
        break;
    case FloatPhase::ReleaseDamping:
    case FloatPhase::ResumeDamping:
    case FloatPhase::CompensationInterrupted:
    case FloatPhase::Float:
    case FloatPhase::Damped:
    case FloatPhase::SupportDamping:
    case FloatPhase::Restore:
        break;
    default:
        return reject();
    }
    const auto result = transport_->sendDetailed(frame);
    if (result == Result::Sent) {
        last_torque_[i] = torque;
        last_kd_[i] = kd;
        last_position_[i].reset();
        last_position_requested_[i].reset();
    }
    return result;
}

hal::CanReceiveResult MotorSession::OffTransport::receive(
    hal::CanFrame& frame, std::chrono::milliseconds timeout)
{
    const auto result = transport_
        ? transport_->receive(frame, timeout) : hal::CanReceiveResult::Error;
    if (result == hal::CanReceiveResult::Error)
        receive_error_ = true;
    return result;
}

MotorSession::MotorSession(const config::MotorRuntimeConfig& config,
                           safety::JointLimiterMap limits, hal::MotorDriver::Now now,
                           const config::FloatSetup* setup, logging::ControlLog* log,
                           const config::PositionSetup* position_setup)
    : limits_(std::move(limits)),
      feedback_timeout_(config.feedback_timeout),
      position_request_period_(config.position_request_period),
      transport_(config, limits_, now),
      driver_(transport_, motorMap(config), limits_, 0xFD, feedback_timeout_, now,
              hal::MotorDriver::PowerFrameFormat::Rs02ZeroPadded,
              position_setup && position_setup->available() && log && log->healthy()
                  ? hal::MotorDriver::ControlPolicy::Supervised
                  : setup && setup->available() ? hal::MotorDriver::ControlPolicy::Float
                                               : hal::MotorDriver::ControlPolicy::Position),
      now_(std::move(now)), control_period_(config.control_period), setup_(setup), log_(log),
      position_setup_(position_setup && position_setup->available() && log && log->healthy()
                          ? position_setup : nullptr)
{
    if (position_setup_) {
        modes_.path_checker_=std::make_unique<safety::PathChecker>(*position_setup_,position_setup_->identity);
        if(position_setup_->teach_enabled && !position_setup_->log_directory.empty()) {
            try {
                modes_.clip_storage_=std::make_unique<teach::ClipStorage>(*position_setup_,position_setup_->log_directory+"/teach");
                modes_.teach_epoch_offset_ns_=std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::system_clock::now().time_since_epoch()).count()-
                    std::chrono::duration_cast<std::chrono::nanoseconds>(now_().time_since_epoch()).count();
            } catch(const std::exception&) {modes_.teach_notice_="Teach 저장 경로 준비 실패 · T 잠금";}
        }
        position_protection_.voltage_warning_v = position_setup_->voltage_warning_v;
        position_protection_.temperature_warning_c = position_setup_->temperature_warning_c;
        position_protection_.overspeed_rad_s = position_setup_->overspeed_rad_s;
    }
    if (setup_ && setup_->available())
        controller_.emplace(*setup_);
    else if (position_setup_)
        controller_.emplace(position_protection_);
}

void MotorSession::start(
    std::unique_ptr<hal::CanTransport> transport, Clock::time_point now)
{
    transport_.attach(std::move(transport));
    beginStop(now);
    serviceStop(now);
    next_position_request_ = now;
    next_voltage_request_ = now;
    last_cycle_ = now;
}

void MotorSession::poll()
{
    transport_.clearReceiveError();
    const bool status_only = powersMayBeOn() && (discarding_delayed_backlog_ ||
        loop_delay_ >= std::chrono::milliseconds{250});
    const auto processed = driver_.poll(receive_frames_per_cycle, status_only);
    discarding_delayed_backlog_ = status_only && processed == receive_frames_per_cycle;
    const bool failed = transport_.receiveError();
    receive_error_edge_ = failed && !last_poll_failed_;
    last_poll_failed_ = failed;
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
        if (const auto status = driver_.motorStatus(joint_names[i]))
            latest_status_[i] = status;
    }
}

void MotorSession::beginStop(Clock::time_point now, bool immediate)
{
    if (immediate || !stop_retry_active_) {
        stop_attempts_ = 0;
        stop_write_error_ = false;
        stop_retry_active_ = true;
        next_stop_attempt_ = immediate ? now : std::max(now, transport_.nextScheduledStop());
    }
}

void MotorSession::settleStop(Clock::time_point now)
{
    if (stop_retry_active_ &&
        ((stop_attempts_ != 0 && driver_.stopConfirmed()) ||
         (stop_attempts_ == max_stop_attempts && now >= next_stop_attempt_) ||
         (modes_.exit_deadline_ && now >= *modes_.exit_deadline_))) {
        stop_retry_active_ = false;
    }
}

void MotorSession::serviceStop(Clock::time_point now, bool immediate)
{
    if (!stop_retry_active_)
        return;
    if (!immediate)
        next_stop_attempt_ = std::max(next_stop_attempt_, transport_.nextScheduledStop());
    if (now < next_stop_attempt_)
        return;

    stop_write_error_ = !driver_.stopAll();
    ++stop_attempts_;
    next_stop_attempt_ = std::max(now + stop_interval, transport_.nextScheduledStop());
}

void MotorSession::requestTelemetry(Clock::time_point now)
{
    if (now >= next_position_request_) {
        position_request_failed_ = !driver_.requestMechanicalPositions();
        next_position_request_ = now + (modes_.recorder_.recording() ? std::chrono::milliseconds{20} : position_request_period_);
    }
    if (now >= next_voltage_request_) {
        voltage_request_failed_ = !driver_.requestBusVoltages();
        next_voltage_request_ = now + voltage_interval;
    }
}

void MotorSession::applyOffRequests(const OffRequests& requests, Clock::time_point now)
{
    const bool starting_exit = requests.exit && !modes_.exit_deadline_;
    modes_.updateExitDeadline(requests.exit, now);

    settleStop(now);
    const bool immediate_stop = starting_exit ||
        (requests.stop && reset_result_ == hal::FaultResetResult::Pending);
    if (requests.stop || modes_.exit_deadline_) {
        reset_requested_ = false;
        if (reset_result_ == hal::FaultResetResult::Pending)
            reset_result_ = driver_.cancelFaultReset();
    }

    // Resolve a reset failure before starting automatic stop retries. An
    // operator STOP/exit is applied first even if the reset could have cleared.
    if (!requests.stop && !modes_.exit_deadline_ &&
        reset_result_ == hal::FaultResetResult::Pending && receive_error_edge_) {
        reset_result_ = driver_.confirmFaultReset();
    }
    const bool lost_stop = previous_stop_confirmed_ && !driver_.stopConfirmed();
    const bool new_fault = !previous_fault_latched_ && driver_.faultLatched();
    if (immediate_stop ||
        (requests.stop && (!modes_.exit_deadline_ || now < *modes_.exit_deadline_)) ||
        (!modes_.exit_deadline_ && reset_result_ != hal::FaultResetResult::Pending &&
         (lost_stop || new_fault || receive_error_edge_))) {
        beginStop(now, immediate_stop);
    }
    serviceStop(now, immediate_stop);

    if (stop_retry_active_ || !driver_.faultLatched()) {
        reset_requested_ = false;
    } else if (!requests.stop && !modes_.exit_deadline_ &&
               reset_result_ != hal::FaultResetResult::Pending) {
        reset_requested_ = reset_requested_ || requests.begin_fault_reset;
        if (reset_requested_ && now >= transport_.nextScheduledStop()) {
            reset_requested_ = false;
            reset_result_ = driver_.beginFaultReset();
            next_position_request_ = now + (modes_.recorder_.recording() ? std::chrono::milliseconds{20} : position_request_period_);
        }
    }

    if (!readyToExit(now) && modes_.phase_ == FloatPhase::Off)
        requestTelemetry(now);
    if (reset_result_ == hal::FaultResetResult::Pending)
        reset_result_ = driver_.confirmFaultReset();

    previous_stop_confirmed_ = driver_.stopConfirmed();
    previous_fault_latched_ = driver_.faultLatched();
}

RobotState MotorSession::state(Clock::time_point now) const
{
    RobotState snapshot;
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
        const auto* name = joint_names[i];
        snapshot.joints[i] = observeJoint(
            name, driver_.feedback(name).value(), latest_status_[i],
            limits_.at(name), now, feedback_timeout_);
    }
    snapshot.zero_pose_range = inZeroPoseRange(snapshot);
    snapshot.float_phase = modes_.phase_;
    snapshot.float_alpha = modes_.ramp_.alpha;
    snapshot.float_prompt = modes_.float_prompt_;
    snapshot.float_notice = modes_.float_notice_;
    if (setup_ && !setup_->available() && modes_.phase_ == FloatPhase::Off && *modes_.float_notice_) {
        for (const auto& reason : setup_->reasons) {
            snapshot.float_notice += "\nFLOAT 잠금: ";
            snapshot.float_notice += reason;
        }
    }
    snapshot.position_active=modes_.phase_==FloatPhase::Position;
    snapshot.position_locked=modes_.position_locked_hold_;
    snapshot.position_checking=bool(modes_.path_request_);
    if(modes_.joint_jog_.active() || modes_.position_jog_queue_size_ ||
        (modes_.path_request_ && modes_.path_request_->kind==safety::PathKind::Jog)) {
        auto goal=modes_.position_jog_queue_size_ ? modes_.position_jog_queue_[modes_.position_jog_queue_size_-1].legs[0].goal : modes_.position_jog_goal_;
        if(modes_.path_request_ && modes_.path_request_->kind==safety::PathKind::Jog)goal=modes_.path_request_->points[0];
        snapshot.jog_remaining_rad=std::abs(goal[modes_.position_jog_axis_]-modes_.position_target_[modes_.position_jog_axis_]);
    }
    snapshot.position_step=static_cast<unsigned>(modes_.position_ramp_.phase());
    snapshot.position_pending=modes_.position_pending_;
    snapshot.position_segment=modes_.motion_source_.segment();
    snapshot.position_remaining=modes_.motion_source_.remaining();
    snapshot.teach_notice=modes_.teach_notice_;
    snapshot.teach_points=modes_.recorder_.clip().count;
    snapshot.teach_recording=modes_.recorder_.recording();
    snapshot.teach_path=modes_.teach_saved_path_.data();
    snapshot.log_lost = log_ ? log_->lost() : 0;
    snapshot.log_failed = log_ && !log_->healthy();
    snapshot.exit_requested = modes_.float_exit_;
    snapshot.stop_confirmed = driver_.stopConfirmed();
    snapshot.stop_retry_active = stop_retry_active_ &&
        (stop_attempts_ == 0 || !snapshot.stop_confirmed);
    snapshot.stop_attempts = stop_attempts_;
    snapshot.stop_write_error = stop_write_error_;
    snapshot.corrected_stop_frame = transport_.correctedStop();
    snapshot.position_request_failed = position_request_failed_;
    snapshot.voltage_request_failed = voltage_request_failed_;
    snapshot.can_receive_failed = last_poll_failed_;
    snapshot.fault_latched = driver_.faultLatched();
    snapshot.fault_reason = driver_.faultReason();
    snapshot.fault_reset = reset_result_;
    snapshot.fault_reset_failure = driver_.faultResetFailureReason();
    return snapshot;
}

bool MotorSession::readyToExit(Clock::time_point now) const
{
    return modes_.readyToExit(now, stop_retry_active_, driver_.stopConfirmed());
}

Clock::time_point MotorSession::nextStopWakeup() const noexcept
{
    const auto retry = stop_retry_active_ ? next_stop_attempt_ : Clock::time_point::max();
    const auto reset = reset_requested_ ? transport_.nextScheduledStop() : Clock::time_point::max();
    return std::min({retry, reset, modes_.exit_deadline_.value_or(Clock::time_point::max())});
}

void MotorSession::stopAfterException() noexcept
{
    if (!transport_.attached())
        return;
    try {
        (void)driver_.stopAllImmediately();
    } catch (...) {
        // Even the transport may have failed. The caller reports unconfirmed stop.
    }
}

}  // namespace raven_control::runtime
