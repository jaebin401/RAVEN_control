#pragma once

#include <chrono>
#include <cstdint>

namespace raven_control::runtime {

using Clock = std::chrono::steady_clock;

struct LoopStats {
    Clock::duration max_lateness{};
    std::uint64_t missed_cycles = 0;
};

class LoopClock {
public:
    LoopClock(Clock::duration period, Clock::time_point start);
    void waitNext(Clock::time_point latest = Clock::time_point::max());
    void advance(Clock::time_point now);

    [[nodiscard]] const LoopStats& stats() const noexcept { return stats_; }
    [[nodiscard]] Clock::time_point next() const noexcept { return next_; }

private:
    Clock::duration period_;
    Clock::time_point next_;
    LoopStats stats_;
};

}  // namespace raven_control::runtime
