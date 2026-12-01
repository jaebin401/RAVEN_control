#include "raven_control/runtime/status_view.hpp"

#include <atomic>
#include <condition_variable>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <utility>

namespace raven_control::runtime {
namespace {

auto milliseconds(Clock::duration duration)
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(duration).count();
}

const char* modeLabel(std::uint8_t mode)
{
    switch (mode) {
    case 0: return "Reset";
    case 1: return "Calibration";
    case 2: return "Run";
    default: return "알 수 없음";
    }
}

}  // namespace

namespace {

const char* phaseLabel(FloatPhase phase)
{
    switch (phase) {
    case FloatPhase::Off: return "OFF";
    case FloatPhase::Preparing: return "FLOAT 준비";
    case FloatPhase::Enabling: return "ENABLING · 0 명령";
    case FloatPhase::RampUp: return "보상 올리기";
    case FloatPhase::ReleaseDamping:
    case FloatPhase::ResumeDamping: return "감쇠 내리기";
    case FloatPhase::CompensationInterrupted: return "보상 중단 · 받침대 위";
    case FloatPhase::Float: return "FLOAT";
    case FloatPhase::Position: return "POSITION";
    case FloatPhase::Damped: return "감쇠 FLOAT";
    case FloatPhase::SupportDamping:
    case FloatPhase::RampDown:
    case FloatPhase::SupportCheck:
    case FloatPhase::ZeroBeforeStop: return "받침 검사";
    case FloatPhase::Restore: return "보상 복구";
    case FloatPhase::Descent: return "댐핑 하강 중: 팔을 받치세요. 이상하면 E-Stop을 누르세요.";
    case FloatPhase::Stopping: return "전원 상태 미확인";
    }
    return "전원 상태 미확인";
}

const char* promptLabel(FloatPromptKind kind)
{
    switch (kind) {
    case FloatPromptKind::Enable:
        return "세 모터를 켭니다. 팔이 받침대 위에 있고, 사람이 팔에서 떨어져 있으며, E-Stop이 손에 닿는지 확인하세요. 안내 0.5초 뒤 새 Y.";
    case FloatPromptKind::Resume:
        return "감쇠를 줄여 FLOAT으로 돌아갑니다. 새 Y로 확인하세요.";
    case FloatPromptKind::CheckSupport:
        return "팔이 받침대 위에 있는지 확인하세요. 새 Y로 받침 검사를 시작합니다.";
    case FloatPromptKind::MotionStart:
        return "작업 구역을 비웠는지 확인하고 새 Y로 시작하세요.";
    case FloatPromptKind::PositionUnlock:
        return "잠긴 HOLD 해제: 정지와 오차를 확인했습니다. 새 Y. 이전 동작은 재개하지 않습니다.";
    case FloatPromptKind::PositionEntry:
        return "POSITION 전환: 작업 구역에서 물러난 뒤 새 Y로 확인하세요.";
    case FloatPromptKind::PositionSupport:
        return "팔을 받침대 위에 둔 뒤 새 Y로 확인하세요.";
    case FloatPromptKind::StopDescent:
        return "팔을 받친 뒤 새 Y로 정지를 확인하세요. 받치지 않으면 팔이 떨어질 수 있습니다.";
    }
    return "";
}

}  // namespace

std::string formatStatus(const StatusFrame& frame)
{
    const auto& state = frame.robot;
    std::ostringstream out;
    out << "\x1b[H\x1b[2J" << emergency_notice << '\n'
        << "RAVEN " << ((state.float_phase == FloatPhase::Off && !state.stop_confirmed)
            ? "전원 상태 미확인" : phaseLabel(state.float_phase))
        << " · Space STOP / 1 OFF / 2 FLOAT / C fault 초기화 / Q 종료\n";
    if(state.position_active) {
        static constexpr const char* steps[]={"Kd 올리기","Kp 올리기","중력보상 올리기","HOLD",
            "받침 검사 α 내리기","받침 관찰","OFF Kp 내리기","OFF Kd 내리기","마지막 0 명령",
            "FLOAT Kp 내리기","FLOAT Kd 내리기","FLOAT 진입 취소","Restore","FLOAT 준비","정지 준비"};
        out<<"POSITION 세부 단계: "<<(state.position_step<std::size(steps) ? steps[state.position_step] : "확인 필요")
            <<" · 구간 "<<state.position_segment+1<<" · 남은 "<<state.position_remaining
            <<" · 조그 남은 "<<state.jog_remaining_rad/radians_per_degree<<"도 · 예약 키 "<<state.position_pending<<(state.position_checking ? " · 경로 검사 중" : "")<<'\n'
            <<(state.position_locked ? "잠긴 HOLD: 최신 피드백·0.3초 정지·오차 1도 이하에서 3과 새 Y\n" :
                "3 HOLD / H 홈 / 4 자동 반복 / 5 재생 / 6 조그 · 시작은 새 Y / 7 IK 잠금\n");
    }
    if(!state.teach_notice.empty())out<<"Teach: "<<state.teach_notice<<(state.teach_recording ? " · 녹화 중" : "")<<" · "<<state.teach_points<<"포인트\n";
    if(!state.teach_path.empty())out<<"Teach 파일: "<<state.teach_path<<'\n';
    if (state.stop_confirmed) {
        out << "정지 확인됨 (마지막 정지 이후 세 축의 Reset 응답)\n";
    } else if (state.float_phase == FloatPhase::Off || state.float_phase == FloatPhase::Preparing ||
               state.float_phase == FloatPhase::Stopping) {
        out << stop_unconfirmed_notice << '\n';
        if (state.stop_retry_active)
            out << "정지 재시도 중 (" << state.stop_attempts << "/5)\n";
    }
    if (state.corrected_stop_frame)
        out << "내부 오류: 정지 프레임을 8바이트 0으로 교정했습니다.\n";
    if (state.stop_write_error)
        out << "정지 프레임 송신 실패가 있었습니다.\n";
    if (state.position_request_failed)
        out << "기계 각도 읽기 요청 실패\n";
    if (state.voltage_request_failed)
        out << "버스 전압 읽기 요청 실패\n";
    if (state.can_receive_failed)
        out << "CAN 수신 오류\n";
    if (state.fault_latched)
        out << "fault: " << state.fault_reason << '\n';
    if (state.fault_reset == hal::FaultResetResult::Pending)
        out << "fault 초기화 중 · OFF\n";
    if (state.fault_reset == hal::FaultResetResult::Cleared)
        out << "프로그램 fault 초기화 완료 · OFF 유지\n";
    if (state.fault_reset == hal::FaultResetResult::Failed)
        out << "fault 초기화 실패: " << state.fault_reset_failure << '\n';

    out << std::fixed << std::setprecision(2);
    for (const auto& joint : state.joints) {
        out << joint.name << " | 각도 ";
        if (joint.position_fresh && joint.position_rad) {
            const auto degrees = *joint.position_rad / radians_per_degree;
            out << degrees << "° · 0°와 차이 " << degrees << "° · 최신";
        } else {
            out << (joint.position_age ? "오래됨" : "무효/미수신");
        }
        if (joint.position_age)
            out << " (" << milliseconds(*joint.position_age) << " ms 경과)";
        if (joint.hard_limit_violation)
            out << " · 하드 리밋 밖";
        if (joint.soft_limit_violation)
            out << " · 소프트 한계 밖";

        out << " | 모터 상태 ";
        if (joint.motor_status) {
            const auto status = *joint.motor_status;
            out << modeLabel(status.mode_state)
                << " (mode " << static_cast<unsigned>(status.mode_state)
                << ", fault 0x" << std::hex << static_cast<unsigned>(status.fault_flags)
                << std::dec << ", 수신 후 "
                << milliseconds(frame.now - status.received_at) << " ms)";
        } else {
            out << "미수신";
        }

        out << " | 버스 전압 ";
        if (joint.voltage_fresh && joint.bus_voltage_v) {
            out << *joint.bus_voltage_v << " V";
            if (*joint.bus_voltage_v > 35.0)
                out << " · 35 V 초과";
        } else {
            out << (joint.voltage_age ? "오래됨" : "미수신");
        }
        if (joint.voltage_age)
            out << " (" << milliseconds(*joint.voltage_age) << " ms 경과)";
        out << '\n';
    }

    out << (state.zero_pose_range ? "0 자세 범위 안 (각도만 확인)" :
                                    "0 자세 범위 밖 또는 각도 미확인")
        << " | 루프 최대 지연 " << milliseconds(frame.loop.max_lateness)
        << " ms · 놓친 주기 " << frame.loop.missed_cycles << '\n';
    if (!frame.notice.empty())
        out << frame.notice << '\n';
    if (!state.float_notice.empty())
        out << state.float_notice << '\n';
    if (state.exit_requested)
        out << "종료 요청 대기 · 팔을 받친 뒤 OFF로 전환하세요.\n";
    if (state.log_failed || state.log_lost)
        out << "FLOAT 기록 오류 또는 누락 " << state.log_lost << "건\n";
    if (state.float_prompt)
        out << promptLabel(state.float_prompt->kind) << '\n';
    if (frame.prompt) {
        out << "원인을 해결했고 팔을 받쳤는지 확인하세요. "
            << "Y를 누르면 모터를 켜지 않고 프로그램의 fault만 초기화합니다.\n";
    }
    return out.str();
}

struct StatusView::Shared {
    explicit Shared(Sink output) : sink(std::move(output)) {}

    Sink sink;
    std::mutex mutex;
    std::condition_variable changed;
    std::optional<StatusFrame> latest;
    std::atomic<bool> running{true};
    bool stopped = false;  // Protected by mutex.
    std::atomic<std::uint64_t> displayed_prompt{0};
    std::atomic<Clock::duration::rep> prompt_timestamp{0};
};

StatusView::StatusView(Sink sink) : shared_(std::make_shared<Shared>(std::move(sink)))
{
    worker_ = std::thread([shared = shared_] {
        constexpr auto screen_period = std::chrono::milliseconds{100};
        auto next = Clock::now();
        while (shared->running.load()) {
            std::optional<StatusFrame> frame;
            {
                std::unique_lock lock(shared->mutex);
                if (!shared->changed.wait_for(lock, screen_period, [&] {
                        return !shared->running.load() || shared->latest.has_value();
                    })) {
                    continue;
                }
                shared->changed.wait_until(lock, next, [&] { return !shared->running.load(); });
                if (!shared->running.load())
                    break;
                frame = std::move(shared->latest);
                shared->latest.reset();
            }
            next = Clock::now() + screen_period;
            try {
                if (frame && shared->running.load() && shared->sink(formatStatus(*frame))) {
                    const auto id = frame->robot.float_prompt ? frame->robot.float_prompt->id :
                        frame->prompt ? frame->prompt->id : 0;
                    if (id != 0 && id != shared->displayed_prompt.load()) {
                        shared->prompt_timestamp.store(Clock::now().time_since_epoch().count());
                        shared->displayed_prompt.store(id);
                    }
                }
            } catch (...) {
                // The operator has not seen the prompt, so Y must remain disarmed.
            }
        }
        {
            std::lock_guard lock(shared->mutex);
            shared->stopped = true;
        }
        shared->changed.notify_all();
    });
}

StatusView::~StatusView()
{
    if (worker_.joinable())
        (void)stopUntil(Clock::now());
}

void StatusView::publish(StatusFrame frame)
{
    std::unique_lock lock(shared_->mutex, std::try_to_lock);
    if (!lock || !shared_->running.load())
        return;
    shared_->latest = std::move(frame);
    shared_->changed.notify_one();
}

std::optional<Clock::time_point> StatusView::promptShownAt(
    std::uint64_t id) const noexcept
{
    if (shared_->displayed_prompt.load() != id)
        return std::nullopt;
    return Clock::time_point{Clock::duration{shared_->prompt_timestamp.load()}};
}

bool StatusView::stopUntil(Clock::time_point deadline) noexcept
{
    std::unique_lock lock(shared_->mutex);
    shared_->running.store(false);
    shared_->changed.notify_all();
    const bool stopped = shared_->changed.wait_until(
        lock, deadline, [&] { return shared_->stopped; });
    // The shared worker state survives a stalled sink. Never wait for it
    // past the deadline, and do not race it with a final terminal write.
    if (worker_.joinable())
        worker_.detach();
    return stopped;
}

}  // namespace raven_control::runtime
