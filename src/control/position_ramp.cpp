#include "raven_control/control/position_ramp.hpp"
#include "raven_control/runtime/robot_state.hpp"

#include <algorithm>
#include <cmath>

namespace raven_control::control {
namespace {

using runtime::radians_per_degree;

double toward(double from, double to, double elapsed_s, double duration_s) noexcept
{
    return elapsed_s >= duration_s ? to : from + (to-from)*(elapsed_s/duration_s);
}

}  // namespace

PositionDampingBounds positionDampingBounds(
    PositionRampPhase phase, double last_sent_kd, double configured_kd,
    double wall_kd) noexcept
{
    const auto between = [](double first, double second) {
        return PositionDampingBounds{std::min(first, second), std::max(first, second)};
    };
    switch (phase) {
    case PositionRampPhase::StartDamping:
    case PositionRampPhase::Restore:
        return between(last_sent_kd, configured_kd);
    case PositionRampPhase::AbortFloatEntry:
        return between(last_sent_kd, 3.0);
    case PositionRampPhase::OffDamping:
        return {0.0, last_sent_kd};
    case PositionRampPhase::FloatDamping:
        return {0.0, std::max(last_sent_kd, wall_kd)};
    case PositionRampPhase::OffZero:
    case PositionRampPhase::StopReady:
        return {0.0, 0.0};
    default:
        return {configured_kd, configured_kd};
    }
}

void PositionRamp::enter(PositionRampPhase phase) noexcept
{
    phase_ = phase;
    anchor_ = accepted_;
    elapsed_s_ = 0;
    wire_anchor_.reset();
}

void PositionRamp::start(bool from_float) noexcept
{
    from_float_ = from_float;
    accepted_ = {0, 0, from_float ? 1.0 : 0.0};
    enter(PositionRampPhase::StartDamping);
}

bool PositionRamp::requestOff(const SupportFeedback& home) noexcept
{
    if (phase_ != PositionRampPhase::Hold || !home.fresh)
        return false;
    for (const auto angle : home.q_rad)
        if (!(std::abs(angle) <= 3*radians_per_degree))
            return false;
    support_reference_rad_ = home.q_rad;
    last_sequence_ = home.sequence;
    enter(PositionRampPhase::SupportLower);
    return true;
}

bool PositionRamp::requestFloat() noexcept
{
    if (phase_ != PositionRampPhase::Hold)
        return false;
    enter(PositionRampPhase::FloatStiffness);
    return true;
}

void PositionRamp::restore() noexcept
{
    if (phase_ != PositionRampPhase::Restore)
        enter(PositionRampPhase::Restore);
}

void PositionRamp::abortFloatEntry() noexcept
{
    if (from_float_ && (phase_ == PositionRampPhase::StartDamping ||
                       phase_ == PositionRampPhase::StartStiffness))
        enter(PositionRampPhase::AbortFloatEntry);
}

void PositionRamp::captureWireAnchor(const PositionRampFrame& last_successfully_sent) noexcept
{
    if (!wire_anchor_)
        wire_anchor_ = last_successfully_sent;
}

std::optional<PositionRampFrame> PositionRamp::wireGains(
    const Tick& tick, const dynamics::JointVector& kp_config,
    const dynamics::JointVector& kd_config, const dynamics::JointVector& wall_kd) const noexcept
{
    if (!wire_anchor_)
        return std::nullopt;
    PositionRampFrame frame{kp_config, kd_config, {}};
    frame.gravity_scale.fill(tick.values.gravity);
    for (std::size_t axis = 0; axis < frame.kp_nm_rad.size(); ++axis) {
        auto& kp = frame.kp_nm_rad[axis];
        auto& kd = frame.kd_nm_s_rad[axis];
        auto& alpha = frame.gravity_scale[axis];
        const auto start_kp = wire_anchor_->kp_nm_rad[axis];
        const auto start_kd = wire_anchor_->kd_nm_s_rad[axis];
        const auto start_alpha = wire_anchor_->gravity_scale[axis];
        switch (phase_) {
        case PositionRampPhase::StartDamping:
            kp = 0;
            kd = toward(start_kd, kd, tick.elapsed_s, 0.3);
            break;
        case PositionRampPhase::StartStiffness:
            kp = toward(start_kp, kp, tick.elapsed_s, 1.0);
            break;
        case PositionRampPhase::OffStiffness:
        case PositionRampPhase::FloatStiffness:
            kp = toward(start_kp, 0, tick.elapsed_s, 1.0);
            break;
        case PositionRampPhase::OffDamping:
        case PositionRampPhase::FloatDamping:
            kp = 0;
            kd = toward(start_kd, 0, tick.elapsed_s, 0.3);
            if (phase_ == PositionRampPhase::FloatDamping)
                kd = std::max(kd, wall_kd[axis]);
            break;
        case PositionRampPhase::AbortFloatEntry:
            kp = toward(start_kp, 0, tick.elapsed_s, 0.2);
            kd = toward(start_kd, 3.0, tick.elapsed_s, 0.2);
            alpha = 1;
            break;
        case PositionRampPhase::Restore:
            kp = toward(start_kp, kp, tick.elapsed_s, 0.2);
            kd = toward(start_kd, kd, tick.elapsed_s, 0.1);
            alpha = toward(start_alpha, 1.0, tick.elapsed_s, 0.2);
            break;
        case PositionRampPhase::OffZero:
        case PositionRampPhase::StopReady:
            kp = kd = alpha = 0;
            break;
        default:
            break;
        }
    }
    return frame;
}

void PositionRamp::observeSupport(const SupportFeedback& feedback) noexcept
{
    if (phase_ != PositionRampPhase::SupportLower && phase_ != PositionRampPhase::SupportObserve)
        return;
    if (!feedback.fresh)
        return; // The session must take the stale-feedback branch instead.
    for (std::size_t i = 0; i < feedback.q_rad.size(); ++i) {
        const double delta = std::abs(feedback.q_rad[i] - support_reference_rad_[i]);
        const bool moved = i == 1 ? delta > 0.5*radians_per_degree : delta >= 2*radians_per_degree;
        if (moved || !(std::abs(feedback.q_rad[i]) <= 3*radians_per_degree)) {
            restore();
            return;
        }
        if (feedback.sequence[i] == last_sequence_[i])
            continue;
        last_sequence_[i] = feedback.sequence[i];
        if (phase_ != PositionRampPhase::SupportObserve)
            continue;
        if (i == 1 && !(std::abs(feedback.torque_nm[i]) <= 0.5)) {
            restore();
            return;
        }
        observed_[i] = std::min(observed_[i]+1, 10U);
    }
}

PositionRamp::Tick PositionRamp::preview(double delta_s) const noexcept
{
    const auto step_s = std::isfinite(delta_s) ? std::clamp(delta_s, 0.0, 0.04) : 0.0;
    const auto elapsed = elapsed_s_ + step_s;
    auto values = accepted_;
    switch (phase_) {
    case PositionRampPhase::StartDamping:
        values.damping = toward(anchor_.damping, 1, elapsed, 0.3);
        break;
    case PositionRampPhase::StartStiffness:
        values.stiffness = toward(anchor_.stiffness, 1, elapsed, 1.0);
        break;
    case PositionRampPhase::StartGravity:
        values.gravity = toward(anchor_.gravity, 1, elapsed, 1.0);
        break;
    case PositionRampPhase::SupportLower:
        values.gravity = toward(anchor_.gravity, 0, elapsed, 2.0);
        break;
    case PositionRampPhase::OffStiffness:
    case PositionRampPhase::FloatStiffness:
        values.stiffness = toward(anchor_.stiffness, 0, elapsed, 1.0);
        break;
    case PositionRampPhase::OffDamping:
    case PositionRampPhase::FloatDamping:
        values.damping = toward(anchor_.damping, 0, elapsed, 0.3);
        break;
    case PositionRampPhase::Restore:
        values.stiffness = toward(anchor_.stiffness, 1, elapsed, 0.2);
        values.damping = toward(anchor_.damping, 1, elapsed, 0.1);
        values.gravity = toward(anchor_.gravity, 1, elapsed, 0.2);
        break;
    default:
        break;
    }
    return {values, elapsed};
}

void PositionRamp::commit(const Tick& sent) noexcept
{
    accepted_ = sent.values;
    elapsed_s_ = sent.elapsed_s;
    switch (phase_) {
    case PositionRampPhase::StartDamping:
        if (accepted_.damping == 1)
            enter(PositionRampPhase::StartStiffness);
        break;
    case PositionRampPhase::StartStiffness:
        if (accepted_.stiffness == 1)
            enter(from_float_ ? PositionRampPhase::Hold : PositionRampPhase::StartGravity);
        break;
    case PositionRampPhase::StartGravity:
        if (accepted_.gravity == 1)
            enter(PositionRampPhase::Hold);
        break;
    case PositionRampPhase::SupportLower:
        if (accepted_.gravity == 0) {
            observed_ = {};
            enter(PositionRampPhase::SupportObserve);
        }
        break;
    case PositionRampPhase::SupportObserve:
        if (elapsed_s_ >= 0.5) {
            if (std::all_of(observed_.begin(), observed_.end(), [](unsigned n) { return n >= 10; }))
                enter(PositionRampPhase::OffStiffness);
            else
                restore();
        }
        break;
    case PositionRampPhase::OffStiffness:
    case PositionRampPhase::FloatStiffness:
        if (accepted_.stiffness == 0)
            enter(phase_ == PositionRampPhase::OffStiffness
                  ? PositionRampPhase::OffDamping : PositionRampPhase::FloatDamping);
        break;
    case PositionRampPhase::OffDamping:
    case PositionRampPhase::FloatDamping:
        if (accepted_.damping == 0) {
            zero_cycles_ = 0;
            enter(phase_ == PositionRampPhase::OffDamping
                  ? PositionRampPhase::OffZero : PositionRampPhase::FloatReady);
        }
        break;
    case PositionRampPhase::AbortFloatEntry:
        if (elapsed_s_ >= 0.2)
            enter(PositionRampPhase::FloatReady);
        break;
    case PositionRampPhase::OffZero:
        if (++zero_cycles_ >= 3)
            enter(PositionRampPhase::StopReady);
        break;
    case PositionRampPhase::Restore:
        if (accepted_.stiffness == 1 && accepted_.damping == 1 && accepted_.gravity == 1)
            enter(PositionRampPhase::Hold);
        break;
    default:
        break;
    }
}

}  // namespace raven_control::control
