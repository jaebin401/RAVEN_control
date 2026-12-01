#include "raven_control/runtime/motor_session.hpp"
#include <cstdio>
namespace raven_control::runtime {
void ModeManager::updateTeach(MotorSession& motors,FloatInputs& input,Clock::time_point now)
{
    if(!motors.position_setup_ || !motors.position_setup_->teach_enabled || !clip_storage_)return;
    const auto samples=motors.readFeedback();
    const bool off=phase_==FloatPhase::Off;
    const bool floating=phase_==FloatPhase::Float || (phase_==FloatPhase::Damped && ramp_.alpha==1);
    const bool active=floating;
    if(off)motors.safety_.observeMotion(samples,now,false);
    bool fresh=true;
    for(const auto& sample:samples) fresh &= sample.valid && sample.received_at<=now &&
        now-sample.received_at<=(active ? std::chrono::milliseconds{60} : std::chrono::milliseconds{100});
    const bool interruption=input.stop || input.disconnected || input.quit || input.term ||
        input.request_position || input.request_float || input.request_off || (!off && !floating) ||
        motors.driver_.faultLatched() || !fresh;
    if(interruption) {
        saving_may_resume_=false;
        recorder_.interrupt();
        if(teach_candidate_id_) {path_checker_->cancel();teach_candidate_id_.reset();teach_candidate_.reset();}
        if(input.stop || input.quit || input.term || input.disconnected || motors.driver_.faultLatched()) {
            clip_storage_->cancel();saving_job_.reset();
        }
        if(recorder_.clip().count)teach_notice_="녹화 중단 · 자동 저장 안 함 · V 저장 / Z 버리기. 정상 종료하면 임시 포인트가 사라집니다.";
    }
    if(auto result=clip_storage_->take()) {
        teach_saved_path_=result->path;
        if(result->success && !result->cancelled && saving_job_ && *saving_job_==result->clip.job &&
            result->clip.identity==motors.position_setup_->identity) {
            saved_clip_=result->clip;recorder_.discard();teach_notice_="저장 완료 · POSITION에서 5와 새 Y로 재생";
        } else {
            if(result->validation_failed && saving_may_resume_ && saving_job_ &&
                *saving_job_==result->clip.job && !result->cancelled && !interruption)
                recorder_.resume(now);
            teach_notice_=result->cancelled ? "저장 등록 취소 · 파일은 남아 있을 수 있음 · 재생 불가" :
                (result->error ? result->error : "저장 등록 취소 · 이전 동작 보존");
        }
        saving_job_.reset();saving_may_resume_=false;
    }
    if(!teach_candidate_id_ && !path_request_)(void)path_checker_->take();
    if(teach_candidate_id_) if(auto result=path_checker_->take()) {
        if(result->request.id==*teach_candidate_id_ && !result->error && teach_candidate_ &&
            recorder_.recording() && recorder_.append(*teach_candidate_,now))teach_notice_="포인트 추가 · Enter 추가 / X 삭제 / V 저장 / Z 버리기";
        else teach_notice_=result->error ? result->error : "포인트 추가 취소 · 다시 Enter";
        teach_candidate_id_.reset();teach_candidate_.reset();
    }
    if(input.request_position && (recorder_.clip().count || saving_job_ || teach_candidate_id_)) {
        input.request_position=false;input.position_request=0;
        teach_notice_="임시 포인트가 남아 있습니다. V 저장 또는 Z 버리기 후 3";
    }
    if(input.teach_action==5) {
        if(clip_storage_->busy()) {teach_notice_="검사·저장 중에는 Z를 받지 않습니다. STOP으로 등록 취소";return;}
        recorder_.discard();path_checker_->cancel();teach_candidate_id_.reset();teach_candidate_.reset();
        clip_storage_->cancel();saving_job_.reset();teach_notice_="임시 포인트 버림 · 이전 저장 동작 보존";return;
    }
    if(interruption || input.stop)return;
    if(input.teach_action==1) {
        if((off || floating) && !float_prompt_ && !prompt_ && !motors.reset_requested_ &&
            (!off || motors.driver_.stopConfirmed()) && !recorder_.clip().count && !clip_storage_->busy() &&
            motors.safety_.onStand(samples,motors.position_protection_,motors.feedbackRatios(),now,active,false)) {
            recorder_.start(floating,now);teach_notice_="녹화 중 · OFF에서는 팔을 계속 받치세요 · Enter 포인트 / V 저장 / Z 버리기";
        } else teach_notice_="T 거부 · 0 자세, 0.3초 정지, 최신 피드백과 잠금·전환 상태 확인";
    }
    recorder_.observe(samples,now);
    if(input.teach_action==2 && !teach_candidate_id_ && !clip_storage_->busy()) {
        if(auto point=recorder_.candidate(now)) {
            safety::PathRequest request;request.id=next_path_id_++;request.identity=motors.position_setup_->identity;
            request.kind=safety::PathKind::Point;request.from=point->q;
            if(path_checker_->submit(request)){teach_candidate_=*point;teach_candidate_id_=request.id;}
            else teach_notice_="경로 검사 중 · 다시 Enter";
        } else teach_notice_="포인트 거부 · T 이후 새 0.3초 측정, 0.5도 정지, 1도 차이와 0.5초 간격 확인";
    }
    if(input.teach_action==3 && !clip_storage_->busy()) {
        if(teach_candidate_id_){path_checker_->cancel();teach_candidate_id_.reset();teach_candidate_.reset();}
        recorder_.eraseLast();teach_notice_="마지막 포인트 삭제";}
    if(input.teach_action==4 && !teach_candidate_id_ && !clip_storage_->busy()) {
        auto clip=recorder_.clip();clip.identity=motors.position_setup_->identity;clip.job=next_save_job_++;
        clip.created_unix_ns=teach_epoch_offset_ns_+std::chrono::duration_cast<std::chrono::nanoseconds>(now.time_since_epoch()).count();
        if(clip.count>=2 && clip_storage_->save(clip)) {
            saving_job_=clip.job;saving_may_resume_=recorder_.recording();recorder_.interrupt();
            std::snprintf(teach_saved_path_.data(),teach_saved_path_.size(),"%s/teach/clip-%lld-%llu.yaml",
                motors.position_setup_->log_directory.c_str(),static_cast<long long>(clip.created_unix_ns),
                static_cast<unsigned long long>(clip.job));
            teach_notice_="검사·저장 중 · STOP으로 새 동작 등록 취소 · 표시된 이름의 파일이 남을 수 있음";
        } else teach_notice_="저장 거부 · 2~10포인트 필요. T 전에는 저장하지 않습니다.";
    }
}
}
