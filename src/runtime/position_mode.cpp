#include "raven_control/runtime/motor_session.hpp"
#include <algorithm>
#include <cmath>
#include <exception>

namespace raven_control::runtime {
namespace {

using namespace std::chrono_literals;
using Phase = control::PositionRampPhase;

bool fresh(const hal::MotorFeedback& sample, Clock::time_point now) noexcept
{
    return sample.operation_feedback_valid && sample.operation_received_at <= now &&
           now - sample.operation_received_at <= 60ms;
}

CyclePlan positionStage(Stage stage, const char* reason = nullptr, bool fault = false)
{
    CyclePlan result;
    result.stage = stage;
    result.stop_reason = reason;
    result.fault = fault;
    return result;
}

}  // namespace

CyclePlan ModeManager::planPosition(MotorSession& motors, const FloatInputs& input,
                                    const safety::FeedbackSet& feedback, Clock::time_point now)
{
    const auto& setup = *motors.position_setup_;
    const auto& protection = motors.position_protection_;
    const auto status = motors.safety_.inspect(feedback, protection, motors.feedback_timeout_, {}, now);
    const bool exit = input.quit || input.term.has_value();
    position_exit_requested_ |= exit;
    position_exit_prompt_due_ |= exit;
    const bool interrupted = input.stop || exit || input.disconnected || status.heat ||
        status.high_voltage || status.telemetry_missing || !motors.log_->healthy();
    if (motors.driver_.faultLatched() || !motors.driver_.isEnabled() || motors.last_poll_failed_)
        return positionStage(Stage::Stopping, "모터 fault 또는 CAN 오류 · 팔 낙하 위험", true);

    const auto measured = motors.normalizedPositions(feedback, positions_);
    if (phase_ == FloatPhase::Enabling) {
        if (input.stop || exit || input.disconnected || motors.loop_delay_ > 60ms ||
            motors.safety_.badRunFeedback(feedback, protection, start_positions_)) {
            float_exit_=exit;
            return positionStage(Stage::Stopping, "POSITION 켜기 취소");
        }
        if (!motors.driver_.allRunConfirmed())
            return positionStage(Stage::Enabling);
        if (interrupted || status.feedback_delayed)
            return positionStage(Stage::Stopping, "POSITION 최초 피드백 또는 전압 확인 실패");
        position_from_float_ = false;
    } else if (phase_ != FloatPhase::Position) {
        bool ready = !interrupted && !status.damp && !status.feedback_delayed && !status.speed_limit &&
            ramp_.alpha == 1 && !float_exit_ && motors.safety_.motionStable(now);
        for (std::size_t i = 0; i < measured.size(); ++i) {
            const auto& axis = setup.limits.axes[i];
            ready &= std::abs(feedback[i].velocity_rad_s) <= 0.1 &&
                measured[i] >= axis.soft_min_rad + 2*radians_per_degree &&
                measured[i] <= axis.soft_max_rad - 2*radians_per_degree &&
                motors.controller_->outsideWall(i, measured[i]);
        }
        ready &= setup.stand->inHomeCorridor(measured) ||
                 setup.stand->clearance(measured) >= setup.stand->requiredClearanceM();
        if (input.request_off || input.request_float)
            ready = false;
        if (!ready) {
            if (float_prompt_ && float_prompt_->kind == FloatPromptKind::PositionEntry)
                float_prompt_.reset();
            return planPowered(motors, input, feedback, now);
        }
        if (!float_prompt_ && input.request_position)
            beginPrompt(FloatPromptKind::PositionEntry);
        if (!float_prompt_ || float_prompt_->kind != FloatPromptKind::PositionEntry ||
            !float_prompt_->displayed_at || !input.confirm ||
            now - *float_prompt_->displayed_at < 500ms ||
            now - *float_prompt_->displayed_at >= 5s) {
            if (float_prompt_ && float_prompt_->kind == FloatPromptKind::PositionEntry &&
                float_prompt_->displayed_at && now - *float_prompt_->displayed_at >= 5s)
                float_prompt_.reset();
            auto waiting = input;
            waiting.confirm = false;
            return planPowered(motors, waiting, feedback, now);
        }
        position_from_float_ = true;
    }

    if (phase_ != FloatPhase::Position) {
        position_preparing_ = false;
        position_target_ = start_positions_ = positions_ = measured;
        position_ramp_.start(position_from_float_);
        position_alpha_.fill(position_from_float_ ? 1.0 : 0.0);
        position_locked_hold_ = false;
        position_release_used_ = position_releasing_ = position_recovering_ = false;
        position_deviation_ = {};
        position_pending_ = 0;
        motion_source_.cancel();joint_jog_.cancel();position_jog_queue_size_=0;position_jog_ready_=false;
        path_checker_->cancel();path_request_.reset();
        position_environment_warning_=position_gravity_limited_=false;
        position_exit_prompt_due_=false;
        position_exit_requested_ = false;
        position_disconnected_at_.reset();
        enter(FloatPhase::Position, now, "POSITION 진입 중");
        return positionStage(Stage::Position);
    }

    positions_ = measured;
    if (status.speed_limit || std::any_of(feedback.begin(), feedback.end(),
            [](const auto& sample) { return sample.hard_limit_violation; })) {
        enterDescent(motors, now, "POSITION 한계 위반 · 댐핑 하강");
        return positionStage(Stage::SafeDescent);
    }
    if (input.disconnected && !position_disconnected_at_)
        position_disconnected_at_ = now;
    if (position_disconnected_at_ && input.term && *input.term >= *position_disconnected_at_ + 5s) {
        float_exit_ = true;
        return positionStage(Stage::Stopping, "입력 단절 후 명시적 정지 · 팔을 받치세요");
    }
    if (motors.loop_delay_ >= 250ms) {
        position_recovering_ = true;
        position_recovery_count_ = {};
        for (std::size_t i=0; i<3; ++i)
            position_recovery_sequence_[i] = feedback[i].operation_sequence;
    } else if (position_recovering_) {
        bool recovered = true;
        for (std::size_t i=0; i<3; ++i) {
            if (fresh(feedback[i],now) && feedback[i].operation_sequence != position_recovery_sequence_[i]) {
                position_recovery_sequence_[i] = feedback[i].operation_sequence;
                position_recovery_count_[i] = std::min(3U,position_recovery_count_[i]+1);
            }
            recovered &= fresh(feedback[i],now) && position_recovery_count_[i]>=3;
        }
        position_recovering_ = !recovered;
    }
    const auto step = position_ramp_.phase();
    if (input.stop || input.disconnected) position_pending_ = 0;
    else if (input.request_off) position_pending_ = 1;
    else if (input.request_float) {
        if (motors.setup_ && motors.setup_->available()) position_pending_ = 2;
        else float_notice_ = "FLOAT 잠금: 이동하지 않습니다.";
    }
    if (status.dangerous_voltage) float_notice_ = "35 V 이상 · 팔을 받치고 물리 E-Stop을 준비하세요.";
    else if (status.high_voltage || status.heat || status.telemetry_missing)
        float_notice_ = "전압·온도 확인 필요 · 새 동작 금지. 홈에서 1과 새 Y로 끄세요.";
    position_environment_warning_ |= status.high_voltage || status.heat || status.telemetry_missing;
    bool voltage_safe = !status.telemetry_missing;
    for (const auto& sample:feedback) voltage_safe &= sample.bus_voltage_v < 31.5;
    if (!voltage_safe) position_voltage_safe_since_.reset();
    else if (!position_voltage_safe_since_) position_voltage_safe_since_ = now;
    const bool transition_to_float = step == Phase::FloatStiffness || step == Phase::FloatDamping;
    const bool transition_to_off = step == Phase::OffStiffness || step == Phase::OffDamping || step == Phase::OffZero;
    if (transition_to_float || transition_to_off) {
        bool moved = false;
        for (std::size_t i=0;i<3;++i)
            moved |= fresh(feedback[i],now) && std::abs(positions_[i]-position_transition_reference_[i]) >=
                (transition_to_float ? 1.0 : 2.0)*radians_per_degree;
        if (moved) {
            position_ramp_.restore();
            float_notice_ = "게인 전환 중 움직임 · Restore";
        }
    }
    const bool startup_gains = step == Phase::StartDamping || step == Phase::StartStiffness;
    if (startup_gains) {
        const double tolerance = (position_from_float_ ? 1.0 : 2.0) * radians_per_degree;
        bool moved = false;
        for (std::size_t i = 0; i < positions_.size(); ++i)
            moved |= std::abs(positions_[i] - start_positions_[i]) >= tolerance;
        if (interrupted || status.feedback_delayed || motors.loop_delay_ > 60ms || moved) {
            if (!position_from_float_) {
                float_exit_ = exit;
                return positionStage(Stage::Stopping, "받침대 위 POSITION 켜기 취소");
            }
            if (status.feedback_delayed) {
                enterDescent(motors, now, "POSITION 진입 중 피드백 지연 · 댐핑 하강");
                return positionStage(Stage::SafeDescent);
            }
            position_ramp_.abortFloatEntry();
        }
    }

    const bool in_hold = step == Phase::Hold;
    updatePositionMotion(motors,input,status,now);
    const bool home = in_hold && !motion_source_.active() && !joint_jog_.active() &&
        !path_request_ && !position_releasing_ && (!position_home_arrived_ ||
        now-*position_home_arrived_>=300ms) && motors.safety_.onStand(
        feedback, protection, motors.feedbackRatios(), now, true, false);
    if (input.stop || input.disconnected) {
        float_prompt_.reset();
        position_locked_hold_ |= input.disconnected;
    }
    if (in_hold && position_locked_hold_ && !position_disconnected_at_ && input.request_position &&
        !status.feedback_delayed && !position_recovering_ && motors.safety_.motionStable(now)) {
        bool close = true;
        for (std::size_t i=0; i<3; ++i)
            close &= std::abs(position_target_[i]-measured[i]) <= radians_per_degree;
        if (close) beginPrompt(FloatPromptKind::PositionUnlock);
    }
    if (float_prompt_ && float_prompt_->kind == FloatPromptKind::PositionUnlock) {
        bool valid = !position_disconnected_at_ && !status.feedback_delayed &&
            !position_recovering_ && motors.safety_.motionStable(now);
        for (std::size_t i=0; i<3; ++i) valid &= std::abs(position_target_[i]-measured[i])<=radians_per_degree;
        const auto shown = float_prompt_->displayed_at;
        if (!valid || input.stop || (shown && now-*shown>=5s)) float_prompt_.reset();
        else if (shown && input.confirm) {
            position_locked_hold_ = position_release_used_ = false;
            position_deviation_ = {};
            position_pending_ = 0;
            float_prompt_.reset();
        }
    }
    if (in_hold && !position_locked_hold_ && !input.stop && !input.disconnected && home &&
        (position_pending_==1 || position_pending_==2 || position_exit_prompt_due_)) {
        const bool wants_float = position_pending_ == 2 && !position_exit_requested_;
        bool outside_wall = wants_float && motors.setup_ && motors.setup_->available() &&
            !status.damp;
        for (std::size_t i = 0; outside_wall && i < positions_.size(); ++i)
            outside_wall = motors.controller_->outsideWall(i, positions_[i]);
        if (!wants_float || outside_wall) {
            position_from_float_ = false;
            if (!float_prompt_) {
                beginPrompt(FloatPromptKind::PositionSupport);
                position_exit_to_float_ = wants_float;
                position_pending_ = 0;
                position_exit_prompt_due_ = false;
            }
        }
    }
    if (float_prompt_ && float_prompt_->kind == FloatPromptKind::PositionSupport) {
        bool valid = home && !input.disconnected;
        if (position_exit_to_float_) {
            valid &= motors.setup_ && motors.setup_->available() && !status.damp;
            for (std::size_t i = 0; valid && i < positions_.size(); ++i)
                valid = motors.controller_->outsideWall(i, positions_[i]);
        }
        const auto shown = float_prompt_->displayed_at;
        if (!valid || (shown && now - *shown >= 5s)) {
            float_prompt_.reset();
            position_pending_ = 0;
        } else if (shown && input.confirm) {
            float_prompt_.reset();
            position_transition_reference_ = measured;
            if (position_exit_to_float_) {
                (void)position_ramp_.requestFloat();
            } else {
                control::SupportFeedback support;
                support.q_rad = measured;
                support.fresh = true;
                for (std::size_t i = 0; i < feedback.size(); ++i)
                    support.sequence[i] = feedback[i].operation_sequence;
                (void)position_ramp_.requestOff(support);
            }
        }
    }

    if (!in_hold && !startup_gains && step != Phase::StartGravity &&
        step != Phase::Restore && step != Phase::AbortFloatEntry && step != Phase::OffZero &&
        (interrupted || status.feedback_delayed || motors.loop_delay_ > 60ms)) {
        if (status.feedback_delayed && (step == Phase::FloatStiffness || step == Phase::FloatDamping ||
            step == Phase::OffStiffness || step == Phase::OffDamping)) {
            enterDescent(motors, now, "게인 전환 중 피드백 지연 · 댐핑 하강");
            return positionStage(Stage::SafeDescent);
        }
        position_ramp_.restore();
    }
    if (status.feedback_delayed &&
        (step == Phase::AbortFloatEntry || (step == Phase::Restore && !motors.positionFullGains()))) {
        enterDescent(motors, now, "피드백 지연 · 댐핑 하강");
        return positionStage(Stage::SafeDescent);
    }
    if (in_hold && position_locked_hold_ && float_prompt_ && float_prompt_->kind == FloatPromptKind::PositionSupport)
        float_prompt_.reset();
    if ((in_hold || step == Phase::StartGravity || step == Phase::Restore) &&
        (status.descent || motors.loop_delay_ >= 250ms))
        {position_locked_hold_ = true;position_lock_reason_="피드백 유실 또는 긴 루프 지연 · 잠긴 HOLD";}
    return positionStage(Stage::Position);
}

void ModeManager::executePosition(MotorSession& motors, Clock::time_point now)
{
    if (!motors.position_setup_ || phase_ != FloatPhase::Position)
        return;
    auto& ramp = position_ramp_;
    if(ramp.phase()==Phase::Restore && position_exit_requested_)position_exit_prompt_due_=true;
    const auto& feedback = cycle_feedback_;
    if (!ramp.wireAnchor()) {
        control::PositionRampFrame anchor;
        anchor.gravity_scale = position_alpha_;
        for (std::size_t i = 0; i < motors.last_torque_.size(); ++i) {
            anchor.kd_nm_s_rad[i] = motors.positionLastDamping()[i];
            if (motors.positionLastSent()[i])
                anchor.kp_nm_rad[i] = motors.positionLastSent()[i]->kp_nm_rad;
        }
        if (ramp.phase() == Phase::Restore && !motors.positionFullGains())
            position_target_ = positions_;
        ramp.captureWireAnchor(anchor);
    }

    const bool delayed = position_recovering_ || motors.loop_delay_ >= 250ms || std::any_of(feedback.begin(), feedback.end(),
        [now](const auto& sample) { return !fresh(sample, now); });
    const bool feedback_lost=position_recovering_ || std::any_of(feedback.begin(),feedback.end(),[&](const auto& f){
        return !f.operation_feedback_valid || now-f.operation_received_at>motors.feedback_timeout_;});
    if(feedback_lost) {motion_source_.cancel();joint_jog_.cancel();position_jog_ready_=false;position_jog_queue_size_=0;}
    const auto previous = motors.positionLastSent();
    auto tick = ramp.preview(delayed ? 0 : std::chrono::duration<double>(motors.loop_delay_).count());
    if (!delayed && (ramp.phase() == Phase::SupportLower || ramp.phase() == Phase::SupportObserve)) {
        control::SupportFeedback sample;
        sample.q_rad = positions_;
        sample.fresh = true;
        for (std::size_t i = 0; i < feedback.size(); ++i) {
            sample.sequence[i] = feedback[i].operation_sequence;
            sample.torque_nm[i] = feedback[i].torque_nm;
        }
        const auto before = ramp.phase();
        ramp.observeSupport(sample);
        if (ramp.phase() != before) {
            control::PositionRampFrame anchor;
            anchor.gravity_scale = position_alpha_;
            for (std::size_t i=0;i<3;++i) {
                if (previous[i]) {
                    anchor.kp_nm_rad[i]=previous[i]->kp_nm_rad;
                    anchor.kd_nm_s_rad[i]=previous[i]->kd_nm_s_rad;
                }
            }
            if (!motors.positionFullGains()) position_target_ = positions_;
            ramp.captureWireAnchor(anchor);
            tick = ramp.preview(std::chrono::duration<double>(motors.loop_delay_).count());
        }
    }

    dynamics::JointVector gains_kp{}, gains_kd{}, wall_kd{};
    for (std::size_t i = 0; i < gains_kp.size(); ++i) {
        gains_kp[i] = motors.position_setup_->limits.axes[i].kp_nm_rad;
        gains_kd[i] = motors.position_setup_->limits.axes[i].kd_nm_s_rad;
        if (ramp.phase() == Phase::FloatDamping && motors.setup_ && motors.setup_->available()) {
            const auto& wall = motors.setup_->walls[i];
            const auto margin = std::min(positions_[i] - wall.min_rad,
                                         wall.max_rad - positions_[i]);
            wall_kd[i] = std::clamp(1 - margin/radians_per_degree, 0.0, 1.0) * wall.kd_nm_s_rad;
        }
    }
    auto command = ramp.wireGains(tick, gains_kp, gains_kd, wall_kd).value();
    if (delayed)
        command.gravity_scale = position_alpha_;
    dynamics::JointVector gravity{};
    bool model_failed = false;
    if (!delayed) {
        try {
            gravity = motors.position_setup_->model->compute(positions_);
            model_failed = std::any_of(gravity.begin(), gravity.end(),
                                        [](double value) { return !std::isfinite(value); });
        } catch (const std::exception&) {
            model_failed = true;
        }
        if (model_failed) {
            if (!motors.floated_ && !position_from_float_) {
                motors.stopPowered(now,"α=0 중력 모델 오류 · 전체 정지",false);
                return;
            }
            if (!motors.positionFullGains()) {
                enterDescent(motors, now, "POSITION 중력 모델 오류");
                motors.sendDescent(now);
                return;
            }
            position_locked_hold_ = true;position_lock_reason_="중력 모델 오류 · 잠긴 HOLD";
            motion_source_.cancel();joint_jog_.cancel();
        }
    }

    if(!delayed && !model_failed) for(std::size_t i=0;i<3;++i) {
        if(std::abs(motors.position_setup_->gravity_scale*command.gravity_scale[i]*gravity[i]) >=
            motors.position_setup_->limits.axes[i].gravity_limit_nm) {
            position_environment_warning_=position_gravity_limited_=true;motion_source_.stop();joint_jog_.stop();position_jog_queue_size_=0;
            float_notice_="중력 한도 도달 · 제한 토크로 HOLD · 새 동작 금지";
        }
    }
    const auto phase = ramp.phase();
    const double delta_s=std::clamp(std::chrono::duration<double>(motors.loop_delay_).count(),0.0,0.04);
    const bool motion_active=phase==Phase::Hold && motion_source_.active();
    const bool jog_active=phase==Phase::Hold && joint_jog_.active();
    const auto motion_tick=motion_active ? motion_source_.preview(delta_s) : sources::MotionSource::Tick{};
    const auto jog_tick=jog_active ? joint_jog_.preview(delta_s) : control::JointJog::Tick{};
    position_brake_rate_=motion_tick.rate;
    auto target=position_target_;
    dynamics::JointVector velocity{};
    if(motion_active) {target=motion_tick.target.positions_rad;velocity=motion_tick.target.velocities_rad_s;}
    if(jog_active) {target=jog_tick.target.positions_rad;velocity=jog_tick.target.velocities_rad_s;}
    if(motion_active && motion_source_.contactLeg() && !delayed &&
        feedback[1].operation_sequence!=position_contact_sequence_) {
        position_contact_sequence_=feedback[1].operation_sequence;
        position_contact_streak_=position_target_[1]-positions_[1]>radians_per_degree ?
            std::min(3U,position_contact_streak_+1) : 0;
        if(position_contact_streak_>=3) {
            const bool early=positions_[1]<-3*radians_per_degree;
            beginPositionRelease(motors,true,early);
            position_home_arrived_=now;position_home_released_=true;
            target=position_target_;velocity={};
            positionNotice(early ? "예상보다 일찍 닿음 · 잠긴 HOLD" : "받침대 접촉 · 힘 빼기",now);
        }
    }
    if(position_home_arrived_ && !position_home_released_ && now-*position_home_arrived_>=300ms && !delayed) {
        position_home_released_=true;
        if(position_target_[1]-positions_[1]>.3*radians_per_degree)beginPositionRelease(motors,true,false);
    }
    std::array<control::PositionWirePermit, 3> batch{};
    for (std::size_t i = 0; i < batch.size(); ++i) {
        auto& permit = batch[i];
        permit.phase = phase;
        permit.stationary = !(motion_active || jog_active);
        permit.phase_start_kd = ramp.wireAnchor()->kd_nm_s_rad[i];
        permit.phase_start_kp = ramp.wireAnchor()->kp_nm_rad[i];
        permit.wall_kd = wall_kd[i];
        permit.last_sent = previous[i];
        if (!position_recovering_ && motors.loop_delay_<250ms && fresh(feedback[i],now))
            permit.fresh_q_rad = feedback[i].position_rad;
        const auto ff = delayed || model_failed ? motors.last_torque_[i] :
            motors.position_setup_->gravity_scale * command.gravity_scale[i] * gravity[i];
        permit.expected = {target[i], velocity[i], command.kp_nm_rad[i],
                           command.kd_nm_s_rad[i], ff};
        if (delayed && motors.positionLastRequested()[i]) {
            permit.expected = *motors.positionLastRequested()[i];
            if(feedback_lost || !(motion_active || jog_active)) permit.expected.speed_rad_s=0;
            else {permit.expected.q_rad=target[i];permit.expected.speed_rad_s=velocity[i];}
        }
    }
    bool trip = false;
    if (!position_release_used_ && phase!=Phase::OffZero) {
        for (std::size_t i=0; i<3; ++i) {
            if(!batch[i].fresh_q_rad)continue;
            const auto adjusted = control::preparePositionFrame(motors.position_setup_->limits.axes[i],batch[i]);
            trip |= position_deviation_[i].observe(feedback[i].operation_sequence,
                position_target_[i]-feedback[i].position_rad,
                adjusted && adjusted->drive_speed_limited);
        }
    }
    if (trip) {
        motion_source_.cancel();joint_jog_.cancel();position_jog_ready_=false;position_jog_queue_size_=0;
        if(path_checker_)path_checker_->cancel();path_request_.reset();
        position_locked_hold_ = position_release_used_ = position_releasing_ = true;
        position_lock_reason_="추종 이상 · 1회 힘 빼기 · 잠긴 HOLD";
        position_exit_prompt_due_=false;
        position_release_start_ = position_target_;
        for (std::size_t i=0;i<3;++i) {
            if (const auto adjusted=control::preparePositionFrame(motors.position_setup_->limits.axes[i],batch[i]))
                position_release_start_[i]=adjusted->permit.expected.q_rad;
        }
        for (std::size_t i=0;i<3;++i) {
            const auto& axis=motors.position_setup_->limits.axes[i];
            position_release_goal_[i]=batch[i].fresh_q_rad ?
                std::clamp(*batch[i].fresh_q_rad,axis.soft_min_rad,axis.soft_max_rad) : position_target_[i];
        }
        position_release_s_=0;
        position_pending_=0;
        float_prompt_.reset();
    }
    const bool release_feedback=std::any_of(batch.begin(),batch.end(),[](const auto& p){return p.fresh_q_rad.has_value();});
    const double release_s = position_release_s_ + (release_feedback ?
        std::clamp(std::chrono::duration<double>(motors.loop_delay_).count(),0.0,0.04) : 0);
    if (position_releasing_ && release_feedback) {
        const double x=std::min(1.0,release_s/0.3);
        for(std::size_t i=0;i<3;++i)if(batch[i].fresh_q_rad)
            batch[i].expected.q_rad = position_release_start_[i] +
                (position_release_goal_[i]-position_release_start_[i])*x;
    }
    if(position_releasing_) for(auto& permit:batch) {permit.expected.speed_rad_s=0;permit.stationary=true;}
    const auto result = motors.sendPositionBatch(batch, command.gravity_scale, now);
    for (std::size_t i = 0; i < motors.sent_.size(); ++i) {
        if (motors.sent_[i])
            position_alpha_[i] = command.gravity_scale[i];
    }
    if (result == MotorSession::PositionSend::Descend) {
        enterDescent(motors, now, "POSITION 송신 제한 · 댐핑 하강");
        motors.sendDescent(now);
    } else if (result == MotorSession::PositionSend::Stop) {
        motors.stopPowered(now, "POSITION 송신 또는 전원 오류 · 팔 낙하 위험", true);
    } else if (result == MotorSession::PositionSend::Complete) {
        for (std::size_t i=0;i<3;++i)
            position_target_[i] = motors.positionLastRequested()[i]->q_rad;
        if (position_releasing_ && release_feedback) {
            position_release_s_ = release_s;
            if (release_s>=0.3) position_releasing_=false;
        }
        if(motion_active && motion_source_.active()) {
            const bool was_home=motion_source_.home();motion_source_.commit();
            if(was_home && !motion_source_.active())position_home_arrived_=now;
        }
        if(jog_active && joint_jog_.active())joint_jog_.commit(jog_tick);
        if((!delayed && !model_failed) || phase==Phase::OffZero)ramp.commit(tick);
        if (ramp.phase() == Phase::FloatReady) {
            const bool damped = phase == Phase::AbortFloatEntry;
            ramp_.alpha = last_complete_alpha_ = 1;
            ramp_.kd = damped ? 3 : 0;
            motors.controller_->disarmWalls();
            if(position_exit_requested_)float_exit_=true;
            enter(damped ? FloatPhase::Damped : FloatPhase::Float, now, "FLOAT 전환 완료");
        } else if (ramp.phase() == Phase::StopReady) {
            float_exit_ = position_exit_requested_;
            motors.stopPowered(now, "받침 검사 통과 · 정지 확인 중", false);
        } else if (ramp.phase() == Phase::Hold) {
            if(position_disconnected_at_)float_notice_="입력 단절 · 잠긴 HOLD · 팔을 받치세요. 5초 뒤 새 SIGTERM은 지지 확인 후 전체 정지";
            else if (!position_environment_warning_) {
                if(position_locked_hold_)float_notice_=position_lock_reason_;
                else if(now<position_notice_until_) {} // Preserve the rejected request's reason for the screen worker.
                else if(path_request_)float_notice_="POSITION 경로 검사 중 · HOLD";
                else if(motion_source_.active() || joint_jog_.active())float_notice_="POSITION 경로 검사 통과 · 이동 · Space STOP";
                else float_notice_="POSITION · HOLD";
            }
        }
    } else if (result == MotorSession::PositionSend::Interrupted) {
        motion_source_.stop();joint_jog_.stop();position_jog_queue_size_=0;
        if(path_checker_)path_checker_->cancel();path_request_.reset();position_pending_=0;
        if (phase == Phase::StartDamping || phase == Phase::StartStiffness) {
            if (position_from_float_)
                ramp.abortFloatEntry();
            else
                motors.stopPowered(now, "POSITION 켜기 중 송신 지연", false);
        } else if (phase == Phase::SupportLower || phase == Phase::SupportObserve ||
                   phase == Phase::FloatStiffness || phase == Phase::FloatDamping ||
                   phase == Phase::OffStiffness || phase == Phase::OffDamping) {
            ramp.restore();
        }
    }
}

}  // namespace raven_control::runtime
