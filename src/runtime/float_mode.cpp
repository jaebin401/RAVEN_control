#include "raven_control/runtime/mode_manager.hpp"
#include "raven_control/runtime/motor_session.hpp"

#include <algorithm>
#include <cmath>

namespace raven_control::runtime {
namespace {

using namespace std::chrono_literals;

bool rampingUp(FloatPhase phase) noexcept
{
    return phase == FloatPhase::RampUp || phase == FloatPhase::ReleaseDamping;
}

bool testingSupport(FloatPhase phase) noexcept
{
    return phase == FloatPhase::SupportDamping || phase == FloatPhase::RampDown ||
           phase == FloatPhase::SupportCheck || phase == FloatPhase::ZeroBeforeStop;
}

CyclePlan stopping(const char* reason, bool fault = false) noexcept
{
    CyclePlan plan;
    plan.stage = Stage::Stopping;
    plan.stop_reason = reason;
    plan.fault = fault;
    return plan;
}

CyclePlan stage(Stage value) noexcept
{
    CyclePlan plan;
    plan.stage = value;
    return plan;
}

}  // namespace

bool ModeManager::supported(const MotorSession& motors,
                            const safety::FeedbackSet& feedback, Clock::time_point now,
                            bool active) const
{
    return motors.safety_.onStand(feedback, *motors.setup_, motors.feedbackRatios(), now, active);
}

bool ModeManager::safeEnable(const MotorSession& motors,
                             const safety::FeedbackSet& feedback, Clock::time_point now) const
{
    if (position_preparing_) {
        const auto& setup = motors.position_protection_;
        return !motors.driver_.faultLatched() && motors.driver_.stopConfirmed() &&
            motors.run_mode_requested_ && motors.log_ && motors.log_->healthy() &&
            motors.safety_.onStand(feedback, setup, motors.feedbackRatios(), now, false, false) &&
            motors.safety_.enableFeedbackReady(feedback, setup, now, motors.run_mode_after_, phase_start_) &&
            std::all_of(feedback.begin(), feedback.end(), [&](const auto& sample) {
                const auto& axis = motors.position_setup_->limits.axes[&sample - feedback.data()];
                return sample.position_rad >= axis.soft_min_rad && sample.position_rad <= axis.soft_max_rad;
            });
    }
    return !motors.driver_.faultLatched() && motors.driver_.stopConfirmed() &&
        motors.run_mode_requested_ && motors.log_ && motors.log_->healthy() &&
        supported(motors, feedback, now, false) &&
        motors.safety_.enableFeedbackReady(
            feedback, *motors.setup_, now, motors.run_mode_after_, phase_start_);
}

void ModeManager::enter(FloatPhase phase, Clock::time_point now, const char* notice)
{
    if (phase != FloatPhase::Restore) {
        restore_stop_pending_ = false;
        restore_gravity_limited_ = false;
    }
    phase_ = phase;
    phase_start_ = now;
    ramp_.anchor();
    float_prompt_.reset();
    float_notice_ = notice;
}

void ModeManager::beginPrompt(FloatPromptKind kind)
{
    if (!float_prompt_)
        float_prompt_ = FloatPrompt{next_float_prompt_++, kind, std::nullopt};
}

void ModeManager::armFloatPrompt(std::uint64_t id, Clock::time_point shown) noexcept
{
    if (float_prompt_ && float_prompt_->id == id && !float_prompt_->displayed_at)
        float_prompt_->displayed_at = shown;
}

void ModeManager::startPreparation(MotorSession& motors, Clock::time_point now, bool position)
{
    const bool available = position ? motors.position_setup_ != nullptr :
        motors.setup_ && motors.setup_->available();
    if (!available || !motors.controller_ || !motors.log_ || !motors.log_->healthy()) {
        float_notice_ = position ? "POSITION 잠금: 설정 또는 기록을 확인하세요." :
                                   "FLOAT 잠금: 설정 또는 기록을 확인하세요.";
        return;
    }
    if (motors.driver_.faultLatched() || motors.reset_result_ == hal::FaultResetResult::Pending) {
        float_notice_ = "FLOAT 잠금: 먼저 프로그램 fault를 확인하세요.";
        return;
    }
    position_preparing_ = position;
    enter(FloatPhase::Preparing, now, "정지 응답과 0 자세·전압·실행 모드를 확인 중입니다.");
    motors.resetRunModeRequests(now);
    motors.safety_.clearMotion();
    motors.beginStop(now, true);
    motors.serviceStop(now, true);
}

void ModeManager::cancelPreparation(MotorSession& motors, const char* notice)
{
    motors.transport_.disable();
    position_preparing_ = false;
    enter(FloatPhase::Off, motors.now_(), notice);
}

bool ModeManager::powersMayBeOn() const noexcept
{
    return phase_ != FloatPhase::Off && phase_ != FloatPhase::Preparing && phase_ != FloatPhase::Stopping;
}

void ModeManager::enterDescent(MotorSession& motors, Clock::time_point now, const char* notice)
{
    if (phase_ != FloatPhase::Descent) {
        motors.controller_->beginDescent(now, motors.last_torque_);
        enter(FloatPhase::Descent, now, notice);
    }
}

void ModeManager::interruptCompensation(MotorSession& motors,
                                        bool supported, Clock::time_point now, const char* notice)
{
    if (ramp_.alpha == 1) {
        enter(FloatPhase::Damped, now, notice);
    } else if (!supported) {
        enterDescent(motors, now, "보상 중단: 받침을 확인할 수 없어 댐핑 하강합니다.");
    } else if (phase_ != FloatPhase::CompensationInterrupted) {
        enter(FloatPhase::CompensationInterrupted, now,
              "보상 중단 · 받침대 위: 팔을 받친 채 1과 새 Y로 받침 검사를 하세요.");
    }
}

void ModeManager::beforePoll(MotorSession& motors, Clock::time_point now)
{
    motors.loop_delay_ = now-motors.last_cycle_;
    motors.last_cycle_ = now;
    if (!powersMayBeOn() || phase_ == FloatPhase::Position ||
        (phase_ == FloatPhase::Enabling && position_preparing_))
        return;
    if (motors.loop_delay_ >= 250ms && motors.floated_)
        enterDescent(motors, now, "루프 지연: 댐핑 하강 중입니다.");
    else if (motors.loop_delay_ > 60ms &&
             (phase_ == FloatPhase::Float || phase_ == FloatPhase::ResumeDamping))
        enter(FloatPhase::Damped, now, "루프 지연: 감쇠 FLOAT.");
}

void ModeManager::onSendBlocked(MotorSession& motors, Clock::time_point now)
{
    if (phase_ == FloatPhase::Descent || phase_ == FloatPhase::Damped)
        return;
    if (phase_ == FloatPhase::Restore) {
        // A failed batch must not advance the ramp or count toward completion.
        phase_start_ += std::min(motors.loop_delay_, now-phase_start_);
        return;
    }
    if (testingSupport(phase_) && ramp_.alpha < 1) {
        ramp_.alpha = last_complete_alpha_;
        enter(FloatPhase::Restore, now, "받침 검사 중 송신 지연: 보상을 복구합니다.");
        return;
    }
    if (rampingUp(phase_))
        ramp_.alpha = last_complete_alpha_;
    interruptCompensation(motors, supported(motors, motors.readFeedback(), now, true), now,
                          "CAN 송신 지연: 감쇠 FLOAT.");
}

void ModeManager::markStopping(Clock::time_point now, const char* reason, bool emergency)
{
    position_preparing_ = false;
    enter(FloatPhase::Stopping, now, reason);
    disconnected_at_.reset();
    if (float_exit_ || emergency)
        exit_deadline_ = now+500ms;
}

void ModeManager::updateExitDeadline(bool request_exit, Clock::time_point now)
{
    if (request_exit && !exit_deadline_)
        exit_deadline_ = now+500ms;
}

bool ModeManager::readyToExit(
    Clock::time_point now, bool stop_pending, bool stop_confirmed) const noexcept
{
    return exit_deadline_ && ((!stop_pending && stop_confirmed) || now >= *exit_deadline_);
}

CyclePlan ModeManager::planPowered(
    MotorSession& motors, const FloatInputs& input, const safety::FeedbackSet& feedback,
    Clock::time_point now)
{
    const auto& protection = phase_ == FloatPhase::Descent && motors.position_setup_
        ? motors.position_protection_ : *motors.setup_;
    const auto safety = motors.safety_.inspect(feedback, protection, motors.feedback_timeout_, motors.loop_delay_, now);
    if (motors.transport_.rejectedWhilePowered()) {
        return stopping("송신 제한 거부: 팔 낙하 위험. 물리 E-Stop을 누르세요.", true);
    }
    if (motors.driver_.faultLatched() || !motors.driver_.isEnabled() || motors.last_poll_failed_) {
        return stopping("모터 fault 또는 CAN 오류: 팔 낙하 위험. 물리 E-Stop을 누르세요.", true);
    }
    if (input.stop)
        float_prompt_.reset();
    if (input.disconnected && !disconnected_at_)
        disconnected_at_ = now;
    if (input.quit || input.term || input.disconnected)
        float_exit_ = true;
    if (disconnected_at_ && input.term && *input.term >= *disconnected_at_ + 5s) {
        return stopping("입력 단절 후 SIGTERM: 정지 확인 중. 팔을 받치세요.", false);
    }

    if (phase_ == FloatPhase::RampUp && !motors.floated_ && (input.stop || float_exit_)) {
        return stopping("보상 시작 전 취소 · 정지 확인 중.", false);
    }
    if (phase_ == FloatPhase::Enabling) {
        if (input.stop || float_exit_ || motors.loop_delay_ > 60ms) {
            return stopping("켜기 중단 · 정지 확인 중.", false);
        }
        if (motors.safety_.badRunFeedback(feedback, *motors.setup_, start_positions_))
            return stopping("Run 확인 후 최초 피드백 오류 · 팔을 받치세요.", true);
        if (!motors.driver_.allRunConfirmed())
            return stage(Stage::Enabling);
        if (safety.high_voltage || safety.telemetry_missing) {
            return stopping("Run 확인 후 전압 확인 실패 · 팔을 받치세요.", true);
        }
        enter(FloatPhase::RampUp, now, "중력보상 올리는 중.");
    }

    positions_ = motors.normalizedPositions(feedback, positions_);

    if (disconnected_at_)
        enterDescent(motors, now, "입력 단절: 팔을 받치세요. 5초 이후 새 SIGTERM은 낙하 위험이 있는 정지를 요청합니다.");
    else if (safety.descent)
        enterDescent(motors, now, "피드백 유실·하드 리밋·과속: 댐핑 하강 중입니다.");

    const bool supported = phase_ == FloatPhase::Descent && motors.position_setup_ ? false :
        this->supported(motors, feedback, now, true);
    if (phase_ != FloatPhase::Descent && !input.disconnected) {
        const bool moved = motors.safety_.movedFrom(positions_, start_positions_);
        const bool startup_pose_valid = motors.safety_.initialPoseValid(positions_, *motors.setup_);
        if (phase_ == FloatPhase::CompensationInterrupted && !supported) {
            enterDescent(motors, now, "보상 중단: 받침을 확인할 수 없어 댐핑 하강합니다.");
        } else if (testingSupport(phase_) && (input.stop || moved || !supported || motors.loop_delay_ > 60ms)) {
            if (safety.feedback_delayed) {
                enterDescent(motors, now, "받침 검사 중 피드백 지연: 댐핑 하강.");
            } else {
                enter(FloatPhase::Restore, now, "받침 검사 실패: 보상을 복구합니다.");
                restore_stop_pending_ = input.stop;
            }
        } else if (rampingUp(phase_) &&
                   (moved || !startup_pose_valid || input.stop || float_exit_ || safety.damp)) {
            // Movement and pose checks are for initial enable only.
            if (!supported)
                enterDescent(motors, now, "보상 올리기 중 받침을 확인할 수 없습니다.");
            else {
                interruptCompensation(motors, true, now, "보상 올리기 중단: 팔을 받친 뒤 확인하세요.");
                if (phase_ == FloatPhase::Damped)
                    beginPrompt(FloatPromptKind::CheckSupport);
            }
        } else if (phase_ == FloatPhase::ResumeDamping && (input.stop || float_exit_ || safety.damp)) {
            enter(FloatPhase::Damped, now, "재개 중단 · 감쇠 FLOAT.");
        } else if (phase_ == FloatPhase::Restore) {
            restore_stop_pending_ |= input.stop;
            if (safety.feedback_delayed)
                enterDescent(motors, now, "보상 복구 중 피드백 지연: 댐핑 하강.");
        } else if (input.stop && phase_ != FloatPhase::CompensationInterrupted &&
                   !testingSupport(phase_)) {
            if (phase_ != FloatPhase::Damped)
                enter(FloatPhase::Damped, now, "STOP · 감쇠 FLOAT.");
            if (!stop_requested_at_)
                stop_requested_at_ = now;
        } else if ((phase_ == FloatPhase::Float || phase_ == FloatPhase::ReleaseDamping) &&
                   (float_exit_ || safety.damp)) {
            enter(FloatPhase::Damped, now, "감쇠 FLOAT: 팔을 받침대에 올려 주세요.");
        }
        if (safety.dangerous_voltage)
            float_notice_ = "35 V 이상: 팔을 받치고 물리 E-Stop을 준비하세요.";
        else if (safety.high_voltage || safety.heat || safety.telemetry_missing)
            float_notice_ = "전압·온도 상태를 확인하고 팔을 받침대에 올려 주세요.";
        if (phase_ != FloatPhase::Restore && stop_requested_at_ && now-*stop_requested_at_ >= 300ms) {
            if (motors.safety_.movingAfterStop(feedback))
                enterDescent(motors, now, "STOP 뒤 계속 움직여 댐핑 하강합니다.");
            stop_requested_at_.reset();
        }
    }

    if (!input.stop && !disconnected_at_) {
        if (input.request_off && phase_ == FloatPhase::Descent)
            beginPrompt(FloatPromptKind::StopDescent);
        else if (input.request_off && !testingSupport(phase_) &&
                 (phase_ == FloatPhase::Float || phase_ == FloatPhase::Damped ||
                  phase_ == FloatPhase::CompensationInterrupted)) {
            if (supported)
                beginPrompt(FloatPromptKind::CheckSupport);
            else
                float_notice_ = "팔을 받침대에 올려 주세요.";
        } else if (input.request_float && phase_ == FloatPhase::Damped &&
                   !safety.damp && !float_exit_ && ramp_.alpha >= 1) {
            beginPrompt(FloatPromptKind::Resume);
        }
    }
    if (float_prompt_ && float_prompt_->displayed_at) {
        const auto age = now-*float_prompt_->displayed_at;
        const auto kind = float_prompt_->kind;
        const bool valid = (kind != FloatPromptKind::CheckSupport || supported) &&
                           (kind != FloatPromptKind::Resume || (!safety.damp && !float_exit_));
        if (!valid || age >= 5s)
            float_prompt_.reset();
        else if (input.confirm && !input.stop) {
            float_prompt_.reset();
            if (kind == FloatPromptKind::StopDescent) {
                return stopping("지지 확인 · 정지 확인 중.", false);
            }
            if (kind == FloatPromptKind::CheckSupport) {
                start_positions_ = positions_;
                enter(FloatPhase::SupportDamping, now, "받침 검사 중.");
            } else if (kind == FloatPromptKind::Resume) {
                enter(FloatPhase::ResumeDamping, now, "감쇠 줄이는 중.");
            }
        }
    }
    return planFloatTorque(motors, safety, supported, now);
}

CyclePlan ModeManager::planFloatTorque(
    MotorSession& motors, const safety::FloatSafety& safety, bool supported, Clock::time_point now)
{
    const auto elapsed = now-phase_start_;
    ramp_.advance(phase_, elapsed);
    bool use_wall = true;
    switch (phase_) {
    case FloatPhase::RampUp:
    case FloatPhase::CompensationInterrupted:
        use_wall = false;
        break;
    case FloatPhase::ReleaseDamping:
    case FloatPhase::ResumeDamping:
        if (elapsed >= 300ms)
            enter(FloatPhase::Float, now, "FLOAT");
        break;
    case FloatPhase::SupportDamping:
        use_wall = false;
        if (elapsed >= 300ms)
            enter(FloatPhase::RampDown, now, "중력보상 내리는 중.");
        break;
    case FloatPhase::RampDown:
        use_wall = false;
        if (elapsed >= 2s)
            enter(FloatPhase::SupportCheck, now, "받침 지지 확인 중.");
        break;
    case FloatPhase::SupportCheck:
        use_wall = false;
        if (elapsed >= 500ms) {
            zero_cycles_ = 0;
            enter(FloatPhase::ZeroBeforeStop, now, "정지 전 0 명령.");
        }
        break;
    default:
        break;
    }

    if (phase_ == FloatPhase::Descent)
        return stage(Stage::SafeDescent);
    auto plan = stage(Stage::Float);
    if (phase_ == FloatPhase::ZeroBeforeStop) {
        for (std::size_t i = 0; i < plan.commands.size(); ++i)
            plan.commands[i].target_rad = positions_[i];
        return plan;
    }
    control::FloatCalculation calculated;
    try {
        calculated = motors.controller_->calculate(positions_, safety.delayed, safety.new_sample,
                                                   ramp_.alpha, ramp_.kd, now, use_wall);
    } catch (...) {
        enterDescent(motors, now, "중력 모델 오류: 댐핑 하강.");
        return stage(Stage::SafeDescent);
    }
    if (phase_ == FloatPhase::Restore) {
        restore_gravity_limited_ = calculated.gravity_limited;
        if (restore_gravity_limited_ && !safety.dangerous_voltage) {
            float_notice_ = (safety.high_voltage || safety.heat || safety.telemetry_missing)
                ? "전압·온도 상태와 중력 한도를 확인하세요. 제한 토크로 복구합니다."
                : "중력 한도에 도달했습니다. 제한 토크로 복구합니다.";
        }
    } else if (calculated.gravity_limited && phase_ != FloatPhase::Damped &&
               phase_ != FloatPhase::CompensationInterrupted && !testingSupport(phase_)) {
        if (phase_ == FloatPhase::RampUp && last_complete_alpha_ < 1)
            ramp_.alpha = last_complete_alpha_;
        interruptCompensation(motors, supported, now, "중력 한도에 도달했습니다. 팔을 받치세요.");
        if (phase_ == FloatPhase::Descent)
            return stage(Stage::SafeDescent);
        if (phase_ == FloatPhase::CompensationInterrupted)
            calculated = motors.controller_->calculate(positions_, safety.delayed, safety.new_sample,
                                                       ramp_.alpha, ramp_.kd, now, false);
    }
    plan.commands = calculated.commands;
    return plan;
}

CyclePlan ModeManager::planFloat(MotorSession& motors, const FloatInputs& requested, Clock::time_point now)
{
    auto input=requested;
    updateTeach(motors,input,now);
    CyclePlan plan;
    if (phase_ == FloatPhase::Off) {
        if ((input.request_float || input.request_position) && !input.stop && !input.quit &&
            !input.disconnected && !input.term)
            startPreparation(motors, now, input.request_position);
        if (phase_ == FloatPhase::Off) {
            plan.float_owned = false;
            return plan;
        }
    }
    cycle_feedback_ = motors.readFeedback();
    motors.safety_.observeMotion(cycle_feedback_, now, powersMayBeOn());
    motors.skip_telemetry_ = false;
    motors.sent_ = {};
    motors.last_commands_ = {};

    if (phase_ == FloatPhase::Preparing) {
        if (input.stop || input.request_off || input.quit || input.term || input.disconnected ||
            motors.driver_.faultLatched() || now-phase_start_ > 15s) {
            cancelPreparation(motors, "FLOAT 켜기 요청을 취소했습니다.");
            plan.float_owned = false;
            return plan;
        }
        motors.applyOffRequests({}, now);
        motors.refreshRunModeRequests(now);
        const bool ready = safeEnable(motors, motors.readFeedback(), now);
        if (!ready && float_prompt_) {
            cancelPreparation(motors, "켜기 조건이 바뀌었습니다.");
            plan.float_owned = false;
            return plan;
        }
        if (ready)
            beginPrompt(FloatPromptKind::Enable);
        if (float_prompt_ && float_prompt_->displayed_at) {
            const auto age = now-*float_prompt_->displayed_at;
            if (age >= 5s) {
                cancelPreparation(motors, "켜기 확인 시간이 지났습니다.");
                plan.float_owned = false;
                return plan;
            }
            if (input.confirm && age >= 500ms) {
                for (std::size_t i = 0; i < start_positions_.size(); ++i)
                    start_positions_[i] = cycle_feedback_[i].position_rad;
                positions_ = start_positions_;
                enter(FloatPhase::Enabling, now, "0 명령 · 세 축의 Run 확인 중.");
                plan.stage = Stage::Enabling;
                plan.activate = true;
            }
        }
        return plan;
    }
    if (phase_ == FloatPhase::Stopping) {
        if ((input.quit || input.term || input.disconnected) && !exit_deadline_) {
            float_exit_ = true;
            updateExitDeadline(true, now);
        }
        plan.stage = Stage::Stopping;
        plan.off = OffRequests{input.stop, false, false};
        return plan;
    }
    if (phase_ == FloatPhase::Position || (phase_ == FloatPhase::Enabling && position_preparing_) ||
        (input.request_position && motors.position_setup_ &&
         (phase_ == FloatPhase::Float || phase_ == FloatPhase::Damped)) ||
        (float_prompt_ && float_prompt_->kind == FloatPromptKind::PositionEntry))
        return planPosition(motors, input, cycle_feedback_, now);
    return planPowered(motors, input, cycle_feedback_, now);
}

void ModeManager::finishCycle(MotorSession& motors, const CyclePlan& plan, Clock::time_point now)
{
    if (!plan.float_owned)
        return;
    if (plan.stage == Stage::Stopping && plan.off && motors.driver_.stopConfirmed() && !exit_deadline_)
        enter(FloatPhase::Off, now);
    if (plan.stage == Stage::Float && !motors.skip_telemetry_) {
        if (phase_ == FloatPhase::ZeroBeforeStop && ++zero_cycles_ >= 3)
            motors.stopPowered(now, "세 축 정지 응답 확인 중.", false);
        else if (ramp_.alpha == 1) {
            if (phase_ == FloatPhase::RampUp)
                enter(FloatPhase::ReleaseDamping, now, "감쇠 줄이는 중.");
            else if (phase_ == FloatPhase::Restore) {
                if (restore_stop_pending_ || stop_requested_at_)
                    stop_requested_at_ = now;
                enter(FloatPhase::Damped, now, restore_gravity_limited_
                    ? "중력 한도에 도달했습니다. 제한 토크로 보상 복구 · 감쇠 FLOAT."
                    : "보상 복구 · 감쇠 FLOAT.");
            }
        }
    }
    motors.logCycle(cycle_feedback_, now);
    if (!motors.skip_telemetry_ &&
        !readyToExit(now, motors.stop_retry_active_, motors.driver_.stopConfirmed()) &&
        phase_ != FloatPhase::Off)
        motors.requestFloatTelemetry(now);
    if (powersMayBeOn() && motors.transport_.rejectedWhilePowered())
        motors.stopPowered(now, "송신 제한 거부: 팔 낙하 위험. 물리 E-Stop을 누르세요.", true);
}

}  // namespace raven_control::runtime
