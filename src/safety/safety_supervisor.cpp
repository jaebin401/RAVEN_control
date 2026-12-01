#include "raven_control/safety/safety_supervisor.hpp"

#include "raven_control/runtime/robot_state.hpp"

#include <algorithm>
#include <cmath>

namespace raven_control::safety {
using namespace std::chrono_literals;
using runtime::radians_per_degree;

void SafetySupervisor::MotionWindow::observe(
    const hal::MotorFeedback& sample, Clock::time_point now, bool active)
{
    const auto time = sample.received_at;
    if (!sample.valid || time > now || now - time > (active ? 60ms : 100ms) ||
        (active && !sample.operation_feedback_valid)) {
        size = 0;
        return;
    }
    if (sample.sample_sequence == sequence)
        return;
    sequence = sample.sample_sequence;
    if (size && time - stamps[(begin+size-1)%capacity] > (active ? 60ms : 100ms))
        size = 0;
    // Keep one sample preceding the 300 ms window to prove coverage.
    while (size > 1 && stamps[(begin+1)%capacity] <= now-300ms) {
        begin = (begin+1)%capacity;
        --size;
    }
    if (size == capacity) {
        begin = (begin+1)%capacity;
        --size;
    }
    const auto index = (begin+size++)%capacity;
    positions[index] = sample.position_rad;
    stamps[index] = time;
}

bool SafetySupervisor::MotionWindow::stable(Clock::time_point now) const noexcept
{
    if (size < 3 || now - stamps[begin] < 300ms)
        return false;
    auto low = positions[begin];
    auto high = low;
    for (std::size_t i = 1; i < size; ++i) {
        low = std::min(low, positions[(begin+i)%capacity]);
        high = std::max(high, positions[(begin+i)%capacity]);
    }
    return high-low <= 0.5*radians_per_degree;
}

void SafetySupervisor::observeMotion(const FeedbackSet& feedback, Clock::time_point now, bool active)
{
    for (std::size_t i = 0; i < windows_.size(); ++i)
        windows_[i].observe(feedback[i], now, active);
}

bool SafetySupervisor::badRunFeedback(const FeedbackSet& feedback, const config::FloatSetup& setup,
                                       const dynamics::JointVector& start) const noexcept
{
    for (std::size_t i = 0; i < feedback.size(); ++i) {
        const auto& sample = feedback[i];
        if (sample.operation_feedback_valid &&
            (sample.fault_flags || sample.first_run_temperature_celsius >= setup.temperature_warning_c ||
             std::abs(sample.first_run_position_rad-start[i]) > 2*radians_per_degree ||
             sample.temperature_celsius >= setup.temperature_warning_c ||
             std::abs(sample.position_rad-start[i]) > 2*radians_per_degree ||
             sample.hard_limit_violation))
            return true;
    }
    return false;
}

bool SafetySupervisor::movingAfterStop(const FeedbackSet& feedback) const noexcept
{
    return std::any_of(feedback.begin(), feedback.end(), [](const auto& sample) {
        return sample.operation_feedback_valid && std::abs(sample.velocity_rad_s) > 0.3;
    });
}

bool SafetySupervisor::initialPoseValid(const dynamics::JointVector& positions,
                                        const config::FloatSetup& setup) const noexcept
{
    for (std::size_t i = 0; i < positions.size(); ++i) {
        const auto q = positions[i];
        if (!(std::abs(q) <= 3*radians_per_degree && q >= setup.walls[i].min_rad &&
            q <= setup.walls[i].max_rad))
            return false;
    }
    return true;
}

bool SafetySupervisor::movedFrom(const dynamics::JointVector& positions,
                                 const dynamics::JointVector& initial) const noexcept
{
    for (std::size_t i = 0; i < positions.size(); ++i)
        if (std::abs(positions[i]-initial[i]) >= 2*radians_per_degree)
            return true;
    return false;
}

bool SafetySupervisor::onStand(const FeedbackSet& feedback, const config::FloatSetup& setup,
                               const dynamics::JointVector& ratios, Clock::time_point now,
                               bool active, bool require_wall_clearance) const
{
    for (std::size_t i = 0; i < feedback.size(); ++i) {
        const auto& sample = feedback[i];
        const auto uncertainty = active ?
            720*radians_per_degree/65535/ratios[i]+1e-12 : 0;
        if (!sample.valid || sample.received_at > now ||
            now-sample.received_at > (active ? 60ms : 100ms) ||
            std::abs(sample.position_rad) > 3*radians_per_degree ||
            (active && !sample.operation_feedback_valid) || sample.hard_limit_violation ||
            (require_wall_clearance && (sample.position_rad <= setup.walls[i].min_rad+uncertainty ||
             sample.position_rad >= setup.walls[i].max_rad-uncertainty)) || !windows_[i].stable(now))
            return false;
    }
    return true;
}

bool SafetySupervisor::motionStable(Clock::time_point now) const noexcept
{
    return std::all_of(windows_.begin(), windows_.end(),
                       [now](const auto& window) { return window.stable(now); });
}

bool SafetySupervisor::enableFeedbackReady(
    const FeedbackSet& feedback, const config::FloatSetup& setup, Clock::time_point now,
    Clock::time_point run_mode_after, Clock::time_point preparation_start) const
{
    for (const auto& sample : feedback) {
        if (sample.source != hal::MotorFeedbackSource::MechanicalPosition ||
            sample.run_mode != std::optional<std::uint8_t>{0} ||
            sample.run_mode_received_at < run_mode_after || sample.run_mode_received_at > now ||
            now-sample.run_mode_received_at > 1s || !sample.bus_voltage_valid ||
            sample.bus_voltage_received_at < preparation_start ||
            sample.bus_voltage_received_at > now || now-sample.bus_voltage_received_at > 1s ||
            sample.bus_voltage_v < 24 || sample.bus_voltage_v >= setup.voltage_warning_v)
            return false;
    }
    return true;
}

FloatSafety SafetySupervisor::inspect(
    const FeedbackSet& feedback, const config::FloatSetup& setup,
    Clock::duration feedback_timeout, Clock::duration loop_delay, Clock::time_point now)
{
    FloatSafety result;
    result.descent = loop_delay >= 250ms;
    result.damp = loop_delay > 60ms;
    for (std::size_t i = 0; i < feedback.size(); ++i) {
        const auto& sample = feedback[i];
        const auto age = now - sample.operation_received_at;
        const bool valid = sample.operation_feedback_valid && age >= Clock::duration::zero();
        result.new_sample[i] = valid && sample.operation_sequence != seen_[i];
        if (result.new_sample[i]) {
            seen_[i] = sample.operation_sequence;
            speed_streak_[i] = std::abs(sample.velocity_rad_s) > setup.overspeed_rad_s
                ? std::min(speed_streak_[i]+1, 2U) : 0;
        }
        result.speed_limit |= speed_streak_[i] >= 2;
        const bool feedback_delayed = !valid || age > 60ms;
        result.feedback_delayed |= feedback_delayed;
        result.delayed[i] = loop_delay > 60ms || feedback_delayed;
        result.descent |= !valid || age > feedback_timeout || sample.hard_limit_violation;
        const bool voltage_ok = sample.bus_voltage_valid &&
            sample.bus_voltage_received_at <= now && now - sample.bus_voltage_received_at <= 1s;
        result.high_voltage |= voltage_ok && sample.bus_voltage_v >= setup.voltage_warning_v;
        result.dangerous_voltage |= voltage_ok && sample.bus_voltage_v >= 35;
        result.heat |= valid && age <= 1s && sample.temperature_celsius >= setup.temperature_warning_c;
        result.telemetry_missing |= !voltage_ok || !valid || age > 1s;
        result.damp |= result.delayed[i];
    }
    result.descent |= result.speed_limit;
    result.damp |= result.heat || result.high_voltage || result.telemetry_missing;
    return result;
}

}  // namespace raven_control::safety
