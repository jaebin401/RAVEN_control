#pragma once

#include "raven_control/dynamics/gravity_model.hpp"

#include <array>
#include <cstdint>
#include <optional>

namespace raven_control::control {

struct PositionRampValues {
    double stiffness = 0;
    double damping = 0;
    double gravity = 0;
};

enum class PositionRampPhase {
    StartDamping, StartStiffness, StartGravity, Hold,
    SupportLower, SupportObserve, OffStiffness, OffDamping, OffZero,
    FloatStiffness, FloatDamping, AbortFloatEntry, Restore, FloatReady, StopReady
};

struct PositionDampingBounds {
    double minimum;
    double maximum;
};

// The caller captures last_sent_kd once per phase, per axis. Partial
// transmissions may update the next phase's origin, never the current one.
[[nodiscard]] PositionDampingBounds positionDampingBounds(
    PositionRampPhase phase, double last_sent_kd, double configured_kd,
    double wall_kd = 0) noexcept;

struct PositionRampFrame {
    dynamics::JointVector kp_nm_rad{};
    dynamics::JointVector kd_nm_s_rad{};
    dynamics::JointVector gravity_scale{};
};

struct SupportFeedback {
    dynamics::JointVector q_rad{};
    dynamics::JointVector torque_nm{};
    std::array<std::uint64_t, 3> sequence{};
    bool fresh = false;
};

class PositionRamp {
public:
    struct Tick {
        PositionRampValues values;
        double elapsed_s;
    };

    // The caller authorizes OFF with fresh measured q after the Run handshake.
    void start(bool from_float) noexcept;
    [[nodiscard]] bool requestOff(const SupportFeedback& home) noexcept;
    [[nodiscard]] bool requestFloat() noexcept;
    void restore() noexcept;
    void observeSupport(const SupportFeedback& feedback) noexcept;
    [[nodiscard]] Tick preview(double control_delta_s) const noexcept;
    void commit(const Tick& sent_to_every_axis) noexcept;

    // Capture the actual axis values once on entry, including an earlier
    // partial transmission. Retrying the same phase keeps its original anchor.
    void captureWireAnchor(const PositionRampFrame& last_successfully_sent) noexcept;
    [[nodiscard]] const std::optional<PositionRampFrame>& wireAnchor() const noexcept
    { return wire_anchor_; }
    [[nodiscard]] std::optional<PositionRampFrame> wireGains(
        const Tick& preview, const dynamics::JointVector& kp_config,
        const dynamics::JointVector& kd_config, const dynamics::JointVector& wall_kd = {}) const noexcept;
    void abortFloatEntry() noexcept;
    [[nodiscard]] PositionRampPhase phase() const noexcept { return phase_; }
    [[nodiscard]] PositionRampValues accepted() const noexcept { return accepted_; }

private:
    void enter(PositionRampPhase phase) noexcept;
    PositionRampValues accepted_{};
    PositionRampValues anchor_{};
    PositionRampPhase phase_ = PositionRampPhase::StartDamping;
    double elapsed_s_ = 0;
    bool from_float_ = false;
    unsigned zero_cycles_ = 0;
    std::optional<PositionRampFrame> wire_anchor_;
    dynamics::JointVector support_reference_rad_{};
    std::array<std::uint64_t, 3> last_sequence_{};
    std::array<unsigned, 3> observed_{};
};

}  // namespace raven_control::control
