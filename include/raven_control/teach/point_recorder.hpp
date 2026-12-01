#pragma once
#include "raven_control/safety/safety_supervisor.hpp"
#include "raven_control/runtime/loop_clock.hpp"
#include <array>
namespace raven_control::teach {
struct RecordedPoint {
    dynamics::JointVector q{};
    std::array<runtime::Clock::time_point,3> observed{};
    bool floating=false;
};
struct PointClip {
    std::uint64_t identity=0,job=0;
    std::int64_t created_unix_ns=0;
    std::array<RecordedPoint,10> points{};
    std::size_t count=0;
};
class PointRecorder {
public:
    void start(bool floating,runtime::Clock::time_point now) noexcept;
    void resume(runtime::Clock::time_point now) noexcept {clearHistory();started_=now;recording_=true;}
    void interrupt() noexcept {recording_=false;clearHistory();}
    void discard() noexcept {interrupt();clip_.count=0;last_added_.reset();}
    void eraseLast() noexcept {if(clip_.count)--clip_.count;}
    void observe(const safety::FeedbackSet& samples,runtime::Clock::time_point now) noexcept;
    [[nodiscard]] std::optional<RecordedPoint> candidate(runtime::Clock::time_point now) const noexcept;
    [[nodiscard]] bool append(const RecordedPoint& point,runtime::Clock::time_point now) noexcept;
    [[nodiscard]] bool recording() const noexcept{return recording_;}
    [[nodiscard]] bool floating() const noexcept{return floating_;}
    [[nodiscard]] const PointClip& clip() const noexcept{return clip_;}
private:
    struct Sample {double q=0;runtime::Clock::time_point at{};};
    struct History {std::array<Sample,512> samples{};std::size_t begin=0,size=0;std::uint64_t sequence=0;};
    void clearHistory() noexcept {history_={};}
    std::array<History,3> history_{};
    PointClip clip_{};
    runtime::Clock::time_point started_{};
    std::optional<runtime::Clock::time_point> last_added_;
    bool recording_=false,floating_=false;
};
}
