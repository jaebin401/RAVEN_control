#include "raven_control/runtime/mode_manager.hpp"
#include "raven_control/runtime/startup.hpp"

#include <algorithm>

namespace raven_control::runtime {

void ModeManager::armDisplayedPrompt(std::uint64_t id, Clock::time_point now) noexcept
{
    if (prompt_ && prompt_->id == id && !prompt_->expires_at)
        prompt_->expires_at = now + std::chrono::seconds{5};
}

std::optional<std::uint64_t> ModeManager::promptAwaitingDisplay(const RobotState& state) const noexcept
{
    if (state.float_prompt && !state.float_prompt->displayed_at)
        return state.float_prompt->id;
    if (prompt_ && !prompt_->expires_at)
        return prompt_->id;
    return std::nullopt;
}

CyclePlan ModeManager::plan(MotorSession& motors, input::OperatorEvents events,
                            const RobotState& state, const ExitSignals& exit,
                            std::optional<Clock::time_point> shown, Clock::time_point now)
{
    using input::OperatorEvent;
    const auto has = [&](OperatorEvent key) {
        return std::find(events.commands.begin(), events.commands.end(), key) != events.commands.end();
    };
    const bool quit = exit.quit || has(OperatorEvent::Quit);
    const bool terminated = quit || exit.term.has_value() || exit.hangup;
    if (shown && *shown <= now) {
        if (const auto awaiting = promptAwaitingDisplay(state)) {
            events.commands.erase(std::remove(events.commands.begin(), events.commands.end(),
                                              OperatorEvent::Confirm), events.commands.end());
            if (state.float_prompt && !state.float_prompt->displayed_at)
                armFloatPrompt(*awaiting, *shown);
            else if (!terminated && !events.stop && !events.input_ended)
                armDisplayedPrompt(*awaiting, *shown);
        }
    }

    FloatInputs input{events.stop,
        has(OperatorEvent::Float) && !prompt_ && !has(OperatorEvent::ResetFault),
        has(OperatorEvent::Off), has(OperatorEvent::Confirm), quit,
        events.input_ended || exit.hangup, exit.term,
        has(OperatorEvent::Position) && !prompt_ && !has(OperatorEvent::ResetFault)};
    for (const auto event:events.commands) {
        switch(event) {
        case OperatorEvent::Teach:input.teach_action=1;break;
        case OperatorEvent::AddPoint:input.teach_action=2;break;
        case OperatorEvent::DeletePoint:input.teach_action=3;break;
        case OperatorEvent::SaveClip:input.teach_action=4;break;
        case OperatorEvent::DiscardClip:input.teach_action=5;break;
        case OperatorEvent::Off:input.position_request=1;break;
        case OperatorEvent::Float:input.position_request=2;break;
        case OperatorEvent::Position:input.position_request=3;break;
        case OperatorEvent::Home:input.position_request=8;break;
        case OperatorEvent::Script:input.position_request=4;break;
        case OperatorEvent::Playback:input.position_request=5;break;
        case OperatorEvent::Jog:input.position_request=6;break;
        case OperatorEvent::J0Plus: input.jog_axis=0;input.jog_direction=1;break;
        case OperatorEvent::J0Minus: input.jog_axis=0;input.jog_direction=-1;break;
        case OperatorEvent::J1Minus: input.jog_axis=1;input.jog_direction=-1;break;
        case OperatorEvent::J1Plus: input.jog_axis=1;input.jog_direction=1;break;
        case OperatorEvent::J2Plus: input.jog_axis=2;input.jog_direction=1;break;
        case OperatorEvent::J2Minus: input.jog_axis=2;input.jog_direction=-1;break;
        default:break;
        }
    }
    auto result = planFloat(motors, input, now);
    if (!result.float_owned)
        result.off = update(events, state, now, terminated);
    return result;
}

OffRequests ModeManager::update(
    const input::OperatorEvents& events, const RobotState& state,
    Clock::time_point now, bool signal_exit)
{
    using input::OperatorEvent;
    const bool reset_pending = state.fault_reset == hal::FaultResetResult::Pending;
    const bool exit = signal_exit || events.input_ended ||
        std::find(events.commands.begin(), events.commands.end(), OperatorEvent::Quit) !=
            events.commands.end();

    if (events.stop || exit) {
        prompt_.reset();
        notice_ = exit ? "정지 후 종료를 요청했습니다." : "STOP을 요청했습니다.";
        return {events.stop, false, exit};
    }

    if (prompt_ && (!state.fault_latched || state.stop_retry_active || reset_pending ||
                    prompt_->fault_reason != state.fault_reason ||
                    prompt_->stop_confirmed != state.stop_confirmed)) {
        prompt_.reset();
        notice_ = "상태가 바뀌어 fault 초기화 확인을 취소했습니다.";
        return {};
    }
    if (prompt_ && prompt_->expires_at && now >= *prompt_->expires_at) {
        prompt_.reset();
        notice_ = "fault 초기화 확인 시간이 지났습니다.";
        return {};
    }

    if (events.english_keyboard_notice)
        notice_ = "영문 입력으로 바꾸세요.";
    for (const auto event : events.commands) {
        if(clip_storage_ && event>=OperatorEvent::Teach && event<=OperatorEvent::DiscardClip) {
            notice_.clear();continue;
        }
        switch (event) {
        case OperatorEvent::Off:
            notice_ = "이미 OFF입니다.";
            break;
        case OperatorEvent::Float:
            if (prompt_)
                return {};
            notice_ = "아직 사용할 수 없습니다.";
            break;  // The FLOAT gate independently reports why it is locked.
        case OperatorEvent::Position: case OperatorEvent::Home: case OperatorEvent::Script:
        case OperatorEvent::Playback: case OperatorEvent::Jog: case OperatorEvent::J0Plus:
        case OperatorEvent::J0Minus: case OperatorEvent::J1Minus: case OperatorEvent::J1Plus:
        case OperatorEvent::J2Plus: case OperatorEvent::J2Minus: case OperatorEvent::Teach:
        case OperatorEvent::AddPoint: case OperatorEvent::DeletePoint: case OperatorEvent::SaveClip:
        case OperatorEvent::DiscardClip:
        case OperatorEvent::Unavailable:
            notice_ = "아직 사용할 수 없습니다.";
            break;
        case OperatorEvent::ResetFault:
            if (prompt_ || reset_pending)
                return {};
            if (!state.fault_latched) {
                notice_ = "초기화할 fault가 없습니다.";
            } else if (state.stop_retry_active) {
                notice_ = "정지 재시도가 끝난 뒤 fault 초기화를 요청하세요.";
            } else {
                prompt_ = ResetPrompt{
                    next_prompt_id_++, state.fault_reason, state.stop_confirmed, std::nullopt};
            }
            // Any Y in the current batch arrived before the new prompt.
            return {};
        case OperatorEvent::Confirm:
            if (prompt_ && prompt_->expires_at) {
                prompt_.reset();
                notice_ = "OFF 상태에서 프로그램 fault 초기화를 요청했습니다.";
                return {false, true, false};
            }
            break;
        case OperatorEvent::Quit:
            break;  // Exit and STOP are handled before regular keys.
        }
    }
    return {};
}

}  // namespace raven_control::runtime
