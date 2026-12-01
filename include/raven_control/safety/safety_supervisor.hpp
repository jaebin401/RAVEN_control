#pragma once

#include "raven_control/config/raven_main_config.hpp"
#include "raven_control/hal/motor_driver.hpp"

namespace raven_control::safety {

using FeedbackSet = std::array<hal::MotorFeedback, 3>;

struct FloatSafety {
    std::array<bool, 3> delayed{};
    std::array<bool, 3> new_sample{};
    bool descent = false;
    bool damp = false;
    bool feedback_delayed = false;
    bool high_voltage = false;
    bool dangerous_voltage = false;
    bool heat = false;
    bool telemetry_missing = false;
    bool speed_limit = false;
};

class SafetySupervisor {
public:
    using Clock = hal::MotorDriver::Clock;
    [[nodiscard]] FloatSafety inspect(
        const FeedbackSet& feedback, const config::FloatSetup& setup,
        Clock::duration feedback_timeout, Clock::duration loop_delay,
        Clock::time_point now);
    void observeMotion(const FeedbackSet& feedback, Clock::time_point now, bool active);
    [[nodiscard]] bool onStand(const FeedbackSet& feedback, const config::FloatSetup& setup,
                               const dynamics::JointVector& ratios, Clock::time_point now,
                               bool active, bool require_wall_clearance = true) const;
    [[nodiscard]] bool motionStable(Clock::time_point now) const noexcept;
    [[nodiscard]] bool enableFeedbackReady(const FeedbackSet& feedback, const config::FloatSetup& setup,
                                           Clock::time_point now, Clock::time_point run_mode_after,
                                           Clock::time_point preparation_start) const;
    [[nodiscard]] bool badRunFeedback(const FeedbackSet& feedback, const config::FloatSetup& setup,
                                      const dynamics::JointVector& start) const noexcept;
    [[nodiscard]] bool movingAfterStop(const FeedbackSet& feedback) const noexcept;
    [[nodiscard]] bool initialPoseValid(const dynamics::JointVector& positions,
                                        const config::FloatSetup& setup) const noexcept;
    [[nodiscard]] bool movedFrom(const dynamics::JointVector& positions,
                                 const dynamics::JointVector& initial) const noexcept;
    void clearMotion() noexcept { windows_ = {}; }
    void reset() noexcept { *this = {}; }

private:
    struct MotionWindow {
        static constexpr std::size_t capacity = 320; // 300 ms at the fastest 1 ms setting.
        std::array<double, capacity> positions{};
        std::array<Clock::time_point, capacity> stamps{};
        std::uint64_t sequence = 0;
        std::size_t begin = 0;
        std::size_t size = 0;
        void observe(const hal::MotorFeedback& feedback, Clock::time_point now, bool active);
        [[nodiscard]] bool stable(Clock::time_point now) const noexcept;
    };
    std::array<MotionWindow, 3> windows_{};

    std::array<std::uint64_t, 3> seen_{};
    std::array<unsigned, 3> speed_streak_{};
};

}  // namespace raven_control::safety
