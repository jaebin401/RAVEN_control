#include "raven_control/runtime/motor_session.hpp"

#include "raven_control/hal/rs02_operation_feedback.hpp"
#include "raven_control/hal/mit_torque_codec.hpp"

#include <algorithm>
#include <cmath>
#include <thread>

namespace raven_control::runtime {
namespace {

using namespace std::chrono_literals;
using hal::MotorCommandResult;

bool finished(MotorCommandResult result) noexcept
{
    return result == MotorCommandResult::Sent || result == MotorCommandResult::TargetClamped;
}

}  // namespace

safety::FeedbackSet MotorSession::readFeedback() const
{
    safety::FeedbackSet result{};
    for (std::size_t i = 0; i < result.size(); ++i)
        result[i] = *driver_.feedback(joint_names[i]);
    return result;
}

dynamics::JointVector MotorSession::feedbackRatios() const noexcept
{
    return {transport_.axes_[0].ratio, transport_.axes_[1].ratio, transport_.axes_[2].ratio};
}

dynamics::JointVector MotorSession::normalizedPositions(
    const safety::FeedbackSet& feedback, dynamics::JointVector previous) const
{
    if (loop_delay_ >= 250ms)
        return previous;
    for (std::size_t i = 0; i < feedback.size(); ++i) {
        if (feedback[i].valid && feedback[i].operation_feedback_valid) {
            // Type 2 has no exact zero code. Treat its half-step as zero.
            const double half_lsb = 720*radians_per_degree/65535 / transport_.axes_[i].ratio;
            const auto angle = feedback[i].position_rad;
            previous[i] = std::abs(angle) <= half_lsb+1e-12 ? 0.0 : angle;
        }
    }
    return previous;
}

void MotorSession::resetRunModeRequests(Clock::time_point now)
{
    driver_.clearRunModes();
    transport_.allowRunMode(false);
    run_mode_requested_ = false;
    next_fast_position_ = next_fast_voltage_ = now;
}

void MotorSession::refreshRunModeRequests(Clock::time_point now)
{
    if (driver_.stopConfirmed() && !run_mode_requested_) {
        driver_.clearRunModes();
        transport_.allowRunMode(true);
        run_mode_after_ = now;
        next_run_mode_ = now;
        run_mode_requested_ = true;
    }
    if (run_mode_requested_ && now >= next_run_mode_) {
        (void)driver_.requestRunModes();
        next_run_mode_ = now+200ms;
    }
}

void MotorSession::runOff(const CyclePlan& plan, Clock::time_point now)
{
    if (plan.off)
        applyOffRequests(*plan.off, now);
}

void MotorSession::enableOrSendZero(bool activate, Clock::time_point now)
{
    if (modes_.phase_ != FloatPhase::Enabling)
        return;
    if (activate) {
        transport_.beginEnable();
        controller_->reset();
        safety_.reset();
        modes_.last_complete_alpha_ = modes_.ramp_.alpha = modes_.ramp_.kd = 0;
        last_sent_.fill(now);
        last_torque_ = {};
        floated_ = false;
        blocked_cycles_ = 0;
        if (!finished(driver_.enableAll())) {
            stopPowered(now, "켜기 실패: 팔을 받치고 정지를 확인하세요.", true);
            return;
        }
    }
    control::FloatCommands zero;
    for (std::size_t i = 0; i < zero.size(); ++i)
        zero[i].target_rad = modes_.start_positions_[i];
    sendFloatCommands(zero, now);
}

void MotorSession::runFloat(const control::FloatCommands& commands, Clock::time_point now)
{
    sendFloatCommands(commands, now);
}

void MotorSession::sendDescent(Clock::time_point now)
{
    sendFloatCommands(controller_->descent(now, modes_.positions_), now);
}

void MotorSession::runStopping(const CyclePlan& plan, Clock::time_point now)
{
    if (plan.stop_reason)
        stopPowered(now, plan.stop_reason, plan.fault);
    else if (plan.off)
        applyOffRequests(*plan.off, now);
}

void MotorSession::requestFloatTelemetry(Clock::time_point now)
{
    if (now >= next_fast_voltage_) {
        voltage_request_failed_ = !driver_.requestBusVoltages();
        next_fast_voltage_ = now + 200ms;
    }
    if (modes_.phase_ == FloatPhase::Preparing && now >= next_fast_position_) {
        position_request_failed_ = !driver_.requestMechanicalPositions();
        next_fast_position_ = now + 20ms;
    }
}

bool MotorSession::powersMayBeOn() const noexcept
{
    return modes_.powersMayBeOn();
}

void MotorSession::stopPowered(Clock::time_point now, const char* reason, bool fault)
{
    if (fault && !driver_.faultLatched()) {
        driver_.emergencyFault(reason);
        beginStop(now);
    } else if (fault) {
        beginStop(now);
    } else {
        beginStop(now, true);
        serviceStop(now, true);
    }
    transport_.disable();
    modes_.markStopping(now, reason, emergency_);
}

void MotorSession::sendFloatCommands(
    control::FloatCommands commands, Clock::time_point now)
{
    const double motor_position_lsb = 1440.0*radians_per_degree/65535;
    for (std::size_t i = 0; i < commands.size(); ++i) {
        const auto& limit = limits_.at(joint_names[i]);
        const auto& axis = transport_.axes_[i];
        const auto gap = motor_position_lsb / axis.ratio;
        commands[i].target_rad = std::clamp(commands[i].target_rad,
            limit.softMinRad()+gap, limit.softMaxRad()-gap);
        const auto torque_lsb = 2*hal::RS02_OPERATION_MAX_TORQUE_NM*axis.ratio/65535;
        const double maximum = config::float_absolute_torque_nm[i] - torque_lsb;
        commands[i].torque_nm = std::clamp(commands[i].torque_nm, -maximum, maximum);
        if (modes_.phase_ == FloatPhase::Descent) {
            const double motor_torque = hal::jointToMotorTorque(axis.sign, axis.ratio, commands[i].torque_nm);
            const auto encoded = hal::encodeRs02Torque(motor_torque);
            const double quantized = hal::decodeRs02Torque(encoded)*axis.sign*axis.ratio;
            // Round inward when a negative truncation would increase the last magnitude.
            if (std::abs(quantized) > std::abs(last_torque_[i]) &&
                std::abs(commands[i].torque_nm) < std::abs(last_torque_[i]))
                commands[i].torque_nm = std::copysign(
                    std::max(0.0, std::abs(commands[i].torque_nm)-torque_lsb), commands[i].torque_nm);
        }
    }
    transport_.permitMit(modes_.phase_, commands);
    sent_ = {};
    last_commands_ = commands;
    bool all_sent = true;
    for (std::size_t i = 0; i < commands.size(); ++i) {
        const auto& cmd = commands[i];
        double actual = last_torque_[i];
        const auto result = driver_.sendMitCommand(joint_names[i], cmd.target_rad, 0, 0,
                                                    cmd.kd_nm_s_rad, cmd.torque_nm, &actual);
        if (!finished(result) || (position_setup_ && result == MotorCommandResult::TargetClamped)) {
            all_sent = false;
            skip_telemetry_ = true;
            if (modes_.phase_ == FloatPhase::Restore)
                modes_.ramp_.alpha = modes_.last_complete_alpha_;
            const bool expired = std::any_of(last_sent_.begin(), last_sent_.end(),
                [&](auto stamp) { return now-stamp >= 100ms; });
            if (result != MotorCommandResult::CanWriteWouldBlock || !floated_ ||
                ++blocked_cycles_ >= 3 || expired) {
                stopPowered(now, "CAN 송신 오류: 팔 낙하 위험. 물리 E-Stop을 누르세요.", true);
            } else {
                modes_.onSendBlocked(*this, now);
            }
            break;
        }
        sent_[i] = true;
        last_torque_[i] = actual;
        last_sent_[i] = now;
        controller_->recordSent(i, cmd);
        floated_ |= modes_.ramp_.alpha > 0 && cmd.torque_nm != 0;
    }
    if (all_sent) {
        blocked_cycles_ = 0;
        modes_.last_complete_alpha_ = modes_.ramp_.alpha;
    }
}

void MotorSession::logCycle(const safety::FeedbackSet& feedback, Clock::time_point now) noexcept
{
    if (log_) {
        logging::ControlSample record{now, loop_delay_, static_cast<std::uint8_t>(modes_.phase_),
                    modes_.float_notice_, modes_.ramp_.alpha, driver_.stopConfirmed(), driver_.faultLatched(), feedback,
                    last_commands_, last_torque_, transport_.last_kd_, sent_};
        if(modes_.phase_==FloatPhase::Position) {
            record.position_step=static_cast<unsigned>(modes_.position_ramp_.phase());
            record.segment=modes_.motion_source_.segment();record.pending=modes_.position_pending_;
            record.position_locked=modes_.position_locked_hold_;record.brake_rate=modes_.position_brake_rate_;
            record.path_certified=modes_.motion_source_.active() || modes_.joint_jog_.active();
            if(record.path_certified) {
                record.certified_clearance_m=modes_.joint_jog_.active() ? modes_.position_jog_clearance_ : modes_.motion_source_.clearance();
                record.position_source=modes_.joint_jog_.active() ? 4 :
                    modes_.motion_source_.kind()==safety::PathKind::Home ? 1 :
                    modes_.motion_source_.kind()==safety::PathKind::Script ? 2 :
                    modes_.motion_source_.kind()==safety::PathKind::Playback ? 3 : 6;
            } else if(modes_.position_releasing_)record.position_source=5;
            record.position_requested=position_requested_;
            for(std::size_t i=0;i<3;++i)if(transport_.last_position_[i]) {
                const auto& cmd=*transport_.last_position_[i];record.position_sent[i]=cmd;
                record.position_error[i]=cmd.q_rad-feedback[i].position_rad;
                record.drive_base[i]=cmd.kp_nm_rad*record.position_error[i]+cmd.feedforward_nm;
                record.drive_total[i]=record.drive_base[i]+cmd.kd_nm_s_rad*cmd.speed_rad_s;
                record.speed_limited[i]=std::abs(cmd.speed_rad_s)+88.0/65535 < std::abs(position_requested_[i].speed_rad_s);
            }
        }
        log_->push(record);
    }
}

void MotorSession::emergencyShutdown(const EmergencyWait& wait)
{
    if (!transport_.attached())
        return;
    emergency_ = true;
    modes_.float_exit_ = true;
    const auto start = now_();
    const auto pause = [&](Clock::time_point deadline) {
        if (wait)
            wait(deadline);
        else
            std::this_thread::sleep_until(deadline);
    };
    try {
        if (powersMayBeOn() && floated_) {
            modes_.enterDescent(*this, start, "예외: 최대 10초 동안 하강합니다. 지금 팔을 받치고 물리 E-Stop을 준비하세요.");
            const auto deadline = start+10s;
            auto next = start;
            while (now_() < deadline && modes_.phase_ == FloatPhase::Descent) {
                const auto now = now_();
                poll();
                if (driver_.faultLatched() || !driver_.isEnabled() || last_poll_failed_)
                    break;
                skip_telemetry_ = false;
                sendDescent(now);
                logCycle(readFeedback(), now);
                next = std::max(next+control_period_, now_()+1ms);
                pause(std::min(deadline,next));
            }
        }
    } catch (...) {
        // Stop even if emergency damping itself failed.
    }

    stopAfterException();
    const auto started = now_();
    modes_.enter(FloatPhase::Stopping, started, "예외 정지 확인 중.");
    const auto deadline = started+500ms;
    modes_.exit_deadline_ = deadline;
    beginStop(started);
    while (now_() < deadline && !driver_.stopConfirmed()) {
        try {
            poll();
            applyOffRequests({}, now_());
        } catch (...) {
            stopAfterException();
            break;
        }
        pause(std::min(deadline, now_()+5ms));
    }
}

}  // namespace raven_control::runtime
