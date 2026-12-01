#include "raven_control/runtime/motor_session.hpp"
#include <algorithm>
#include <cmath>
namespace raven_control::runtime {
using namespace std::chrono_literals;
void ModeManager::beginPositionRelease(MotorSession& motors,bool contact,bool lock)
{
    motion_source_.cancel(); joint_jog_.cancel(); position_jog_ready_=false;position_jog_queue_size_=0;
    if(path_checker_) path_checker_->cancel();path_request_.reset();
    position_pending_=0;float_prompt_.reset();
    position_locked_hold_|=lock;
    if(lock)position_exit_prompt_due_=false;
    if(lock)position_lock_reason_=contact ? "예상보다 일찍 닿음 · 잠긴 HOLD" : "추종 이상 · 잠긴 HOLD";
    if(position_release_used_) return;
    position_release_used_=position_releasing_=true;position_release_s_=0;
    position_release_start_=position_target_;position_release_goal_=position_target_;
    for(std::size_t i=0;i<3;++i) {
        const auto& axis=motors.position_setup_->limits.axes[i];
        if(!contact || i==1) position_release_goal_[i]=std::clamp(positions_[i],axis.soft_min_rad,axis.soft_max_rad);
        // Start at the capped target, so force release never pulls back to a pre-cap goal.
        position_release_start_[i]=std::clamp(position_release_start_[i],
            std::max(axis.soft_min_rad,positions_[i]-3*radians_per_degree)+1440*radians_per_degree/65535,
            std::min(axis.soft_max_rad,positions_[i]+3*radians_per_degree)-1440*radians_per_degree/65535);
    }
}
void ModeManager::updatePositionMotion(MotorSession& motors,const FloatInputs& input,
    const safety::FloatSafety& status,Clock::time_point now)
{
    const auto& setup=*motors.position_setup_;
    if(input.quit || input.term) {
        position_exit_prompt_due_=true;
        motion_source_.finishSegment();position_jog_ready_=false;
    }
    const bool stop=input.stop || input.disconnected || status.feedback_delayed ||
        status.heat || status.high_voltage || status.telemetry_missing || !motors.log_->healthy() || motors.loop_delay_>60ms;
    if(stop) {
        if(input.stop && (motion_source_.active() || joint_jog_.active() || path_request_))
            position_exit_prompt_due_=false;
        motion_source_.stop();joint_jog_.stop();position_jog_queue_size_=0;
        if(path_checker_) path_checker_->cancel();path_request_.reset();
        position_pending_=0;position_jog_ready_=false;
        if(float_prompt_ && float_prompt_->kind==FloatPromptKind::MotionStart) float_prompt_.reset();
    }
    if(!motors.log_->healthy())position_environment_warning_=true;
    if(position_locked_hold_ || position_recovering_ || position_releasing_ ||
       position_ramp_.phase()!=control::PositionRampPhase::Hold) return;
    if(position_gravity_limited_) {
        motion_source_.stop();joint_jog_.stop();position_jog_queue_size_=0;position_jog_ready_=false;
        path_checker_->cancel();path_request_.reset();return;
    }
    if(!stop && input.position_request) {
        const int request=input.position_request;
        const bool gate=(request!=2 || (motors.setup_ && motors.setup_->available())) &&
            (request<4 || setup.motion_enabled) && (request!=4 || setup.script_enabled) &&
            (request!=5 || setup.teach_enabled);
        if(!gate) positionNotice("요청한 기능은 잠겨 있습니다. 이동하지 않습니다.",now);
        else if(!position_environment_warning_ || request==1 || request==8) {
            position_pending_=request;
            if(float_prompt_ && float_prompt_->kind==FloatPromptKind::MotionStart)float_prompt_.reset();
            motion_source_.finishSegment();position_jog_ready_=false;
        }
    }
    const auto future_jog_start=[&]{return position_jog_queue_size_ ?
        position_jog_queue_[position_jog_queue_size_-1].legs[0].goal : position_jog_goal_;};
    if(auto result=path_checker_->take()) {
        if(path_request_ && result->request.id==path_request_->id && !result->error &&
            result->request.identity==setup.identity && (result->request.from==position_target_ ||
            (result->request.kind==safety::PathKind::Jog && (joint_jog_.active() || position_jog_queue_size_) &&
            result->request.from==future_jog_start())) &&
            !stop && !position_locked_hold_) {
            const bool continuation=result->request.kind==safety::PathKind::Jog &&
                (joint_jog_.active() || position_jog_queue_size_);
            if(result->request.kind==safety::PathKind::Jog) {
                if(joint_jog_.active() || position_jog_queue_size_) {
                    if(position_jog_queue_size_<position_jog_queue_.size())position_jog_queue_[position_jog_queue_size_++]=*result;
                } else {
                    position_jog_goal_=result->legs[result->count-1].goal;
                    position_jog_clearance_=result->clearance_m;
                    joint_jog_.start(position_target_,position_jog_goal_,
                        position_jog_axis_,setup.limits.axes[position_jog_axis_].max_speed_rad_s);
                }
            } else {
                motion_source_.start(*result);
                if(result->request.kind==safety::PathKind::Lift)position_jog_ready_=true;
            }
            if(!continuation){position_release_used_=false;position_deviation_={};}
            position_home_arrived_.reset();
            position_home_released_=false;position_contact_streak_=0;
            positionNotice("POSITION 경로 검사 통과 · 이동",now);
        } else if(path_request_) {
            positionNotice(result->error ? result->error : "출발 자세 또는 식별값 변경 · 경로 폐기",now);
            position_pending_=0;position_exit_prompt_due_=false;
        }
        path_request_.reset();
    }
    if(!stop && !joint_jog_.active() && position_jog_queue_size_) {
        const auto queued=position_jog_queue_[0];
        for(std::size_t i=1;i<position_jog_queue_size_;++i)position_jog_queue_[i-1]=position_jog_queue_[i];
        --position_jog_queue_size_;
        if(queued.request.from==position_target_ && queued.request.identity==setup.identity) {
            position_jog_goal_=queued.legs[0].goal;position_jog_clearance_=queued.clearance_m;
            joint_jog_.start(position_target_,position_jog_goal_,position_jog_axis_,setup.limits.axes[position_jog_axis_].max_speed_rad_s);
        } else {position_jog_queue_size_=0;positionNotice("조그 출발 자세 변경 · 예약 폐기",now);}
    }
    if(!stop && position_jog_ready_ && !motion_source_.active() && input.jog_axis>=0 &&
        input.jog_axis<3 && input.jog_direction && !path_request_) {
        const auto axis=static_cast<std::size_t>(input.jog_axis);
        const bool busy=joint_jog_.active() || position_jog_queue_size_;
        if(setup.stand->inHomeCorridor(position_target_) && position_target_[1]>setup.stand->accessJ1Rad())
            positionNotice("홈 통로에서는 조그 금지 · H",now);
        else if(busy && (axis!=position_jog_axis_ ||
            (position_jog_goal_[axis]-position_target_[axis])*input.jog_direction<=0))
            positionNotice("현재 관절 이동이 끝난 뒤 다른 축·방향을 누르세요.",now);
        else {
            safety::PathRequest request;request.id=next_path_id_++;request.identity=setup.identity;
            request.kind=safety::PathKind::Jog;request.from=busy ? future_jog_start() : position_target_;
            request.count=1;request.points[0]=request.from;
            request.points[0][axis]+=input.jog_direction*radians_per_degree;
            if(std::abs(request.points[0][axis]-position_target_[axis])<=3*radians_per_degree &&
                position_jog_queue_size_<position_jog_queue_.size()) {
                if(path_checker_->submit(request)){path_request_=request;position_jog_axis_=axis;}
            } else positionNotice("조그 남은 거리 3도 한도 · 추가 입력 거부",now);
        }
    }
    if(stop || motion_source_.active() || joint_jog_.active() || position_jog_queue_size_ || path_request_) return;
    const auto submit=[&](safety::PathKind kind){
        safety::PathRequest request;request.id=next_path_id_++;request.identity=setup.identity;
        request.kind=kind;request.from=position_target_;
        if(kind==safety::PathKind::Script){request.points=setup.showcase;request.count=setup.showcase_count;
            request.transition_s=setup.showcase_transition_s;request.dwell_s=setup.showcase_hold_s;}
        if(kind==safety::PathKind::Playback && saved_clip_) {
            request.count=saved_clip_->count;
            for(std::size_t i=0;i<request.count;++i)request.points[i]=saved_clip_->points[i].q;
        }
        if(!path_checker_->submit(request)) {
            positionNotice("이전 경로 검사 취소 처리 중 · 다시 요청하세요.",now);
            position_pending_=0;position_exit_prompt_due_=false;return false;
        }
        path_request_=request;positionNotice("POSITION 경로 검사 중 · HOLD",now);return true;
    };
    if(position_environment_warning_) {
        bool voltage_ready=position_voltage_safe_since_ && now-*position_voltage_safe_since_>=1s;
        if(position_pending_!=1 && position_pending_!=8)position_pending_=0;
        if((status.high_voltage || status.telemetry_missing || !voltage_ready) &&
            position_pending_==8) {position_pending_=0;positionNotice("전압 안정 확인 전 이동 금지",now);}
    }
    const bool home=motors.safety_.onStand(cycle_feedback_,motors.position_protection_,
        motors.feedbackRatios(),now,true,false);
    if((position_pending_==1 || position_pending_==2 || position_exit_prompt_due_) && !home) {
        if(setup.motion_enabled && (!position_environment_warning_ ||
            (position_voltage_safe_since_ && now-*position_voltage_safe_since_>=1s)))
            (void)submit(safety::PathKind::Home);
        else {positionNotice("홈 이동 잠금 · HOLD 유지. 팔을 받치고 E-Stop 여부를 판단하세요.",now);position_pending_=0;}
        return;
    }
    if(position_pending_==3) {position_pending_=0;positionNotice("POSITION · HOLD",now);}
    if(position_pending_==8) {position_pending_=0;if(!home)(void)submit(safety::PathKind::Home);}
    if(position_pending_>=4 && position_pending_<=6) {
        if(position_pending_==4 && (!setup.showcase_count || !setup.showcase_error.empty())) {
            position_pending_=0;positionNotice("자동 반복 파일을 시작 전에 읽지 못했습니다.",now);return;
        }
        if(position_pending_==5 && (!saved_clip_ || saved_clip_->identity!=setup.identity || (clip_storage_ && clip_storage_->busy()))) {
            position_pending_=0;positionNotice("저장 성공한 동작이 없거나 식별값 변경·저장 중입니다.",now);return;
        }
        position_motion_confirmation_=position_pending_;position_pending_=0;
        beginPrompt(FloatPromptKind::MotionStart);
    }
    if(float_prompt_ && float_prompt_->kind==FloatPromptKind::MotionStart) {
        const auto shown=float_prompt_->displayed_at;
        if(shown && now-*shown>=5s)float_prompt_.reset();
        else if(shown && input.confirm) {
            float_prompt_.reset();
            if(position_motion_confirmation_==5) {
                if(saved_clip_ && saved_clip_->identity==setup.identity && !(clip_storage_ && clip_storage_->busy()))
                    (void)submit(safety::PathKind::Playback);
                else positionNotice("재생 직전 식별값·저장 상태 변경 · 재생 거부",now);
            }
            else if(position_motion_confirmation_==4)(void)submit(safety::PathKind::Script);
            else if(position_motion_confirmation_==6) {
                if(setup.stand->inHomeCorridor(position_target_))(void)submit(safety::PathKind::Lift);
                else position_jog_ready_=true;
            }
        }
    }
}
}
