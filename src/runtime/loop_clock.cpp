#include "raven_control/runtime/loop_clock.hpp"

#include <algorithm>
#include <stdexcept>
#include <thread>

namespace raven_control::runtime {

LoopClock::LoopClock(Clock::duration period, Clock::time_point start)
    : period_(period), next_(start + period)
{
    if (period <= Clock::duration::zero())
        throw std::invalid_argument("Control period must be positive");
}

void LoopClock::waitNext(Clock::time_point latest)
{
    std::this_thread::sleep_until(std::min(next_, latest));
    advance(Clock::now());
}

void LoopClock::advance(Clock::time_point now)
{
    if (now < next_)
        return;
    const auto late = now - next_;
    const auto missed = late / period_;
    stats_.max_lateness = std::max(stats_.max_lateness, late);
    stats_.missed_cycles += static_cast<std::uint64_t>(missed);
    next_ += (missed + 1) * period_;
}

}  // namespace raven_control::runtime
