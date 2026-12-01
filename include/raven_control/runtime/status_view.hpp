#pragma once

#include "raven_control/runtime/mode_manager.hpp"

#include <functional>
#include <memory>
#include <string_view>
#include <thread>

namespace raven_control::runtime {

inline constexpr auto stop_unconfirmed_notice =
    "정지 미확인: 팔을 받친 채 E-Stop을 누르세요.";
inline constexpr auto emergency_notice =
    "키보드 STOP은 안전장치가 아닙니다. 비상시에는 물리 E-Stop을 누르세요.";

struct StatusFrame {
    Clock::time_point now;
    RobotState robot;
    std::optional<ResetPrompt> prompt;
    std::string notice;
    LoopStats loop;
};

[[nodiscard]] std::string formatStatus(const StatusFrame& frame);

class StatusView {
public:
    // Sink returns true when the whole screen was written. It owns any
    // resources it uses so it can finish an in-flight write after stop().
    using Sink = std::function<bool(std::string_view)>;

    explicit StatusView(Sink sink);
    ~StatusView();
    StatusView(const StatusView&) = delete;
    StatusView& operator=(const StatusView&) = delete;

    void publish(StatusFrame frame);
    [[nodiscard]] std::optional<Clock::time_point> promptShownAt(
        std::uint64_t id) const noexcept;
    // Quiesce the only screen writer before the caller emits a final notice.
    [[nodiscard]] bool stopUntil(Clock::time_point deadline) noexcept;

private:
    struct Shared;
    std::shared_ptr<Shared> shared_;
    std::thread worker_;
};

}  // namespace raven_control::runtime
