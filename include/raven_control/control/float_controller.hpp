#pragma once

#include "raven_control/config/raven_main_config.hpp"
#include "raven_control/runtime/robot_state.hpp"

namespace raven_control::control {

struct FloatCommand {
    double target_rad = 0;
    double torque_nm = 0;
    double wall_torque_nm = 0;
    double wall_depth_rad = 0;
    double kd_nm_s_rad = 0;
};
using FloatCommands = std::array<FloatCommand, 3>;

struct FloatCalculation {
    FloatCommands commands{};
    bool gravity_limited = false;
};

struct FloatRamp {
    double alpha = 0;
    double kd = 0;

    void anchor() noexcept;
    void advance(runtime::FloatPhase phase, runtime::Clock::duration elapsed) noexcept;

private:
    double alpha_from_ = 0;
    double kd_from_ = 0;
};

class FloatController {
public:
    explicit FloatController(const config::FloatSetup& setup) : setup_(setup) {}
    void reset() noexcept;
    void disarmWalls() noexcept;
    [[nodiscard]] FloatCalculation calculate(
        const dynamics::JointVector& positions, const std::array<bool, 3>& stale,
        const std::array<bool, 3>& new_sample, double alpha, double kd,
        runtime::Clock::time_point now, bool use_wall = true);
    void recordSent(std::size_t joint, const FloatCommand& command) noexcept;
    void beginDescent(runtime::Clock::time_point now,
                      const dynamics::JointVector& last_torque) noexcept;
    [[nodiscard]] FloatCommands descent(runtime::Clock::time_point now,
                                        const dynamics::JointVector& positions) const noexcept;
    [[nodiscard]] bool outsideWall(std::size_t joint, double position) const noexcept;

private:
    struct WallState {
        std::optional<runtime::Clock::time_point> suspended;
        double decay_from_nm = 0;
        double sent_nm = 0;
        bool armed = true;
    };
    const config::FloatSetup& setup_;
    std::array<WallState, 3> walls_{};
    runtime::Clock::time_point descent_start_{};
    dynamics::JointVector descent_from_{};
};

[[nodiscard]] double fraction(runtime::Clock::duration elapsed,
                              runtime::Clock::duration length) noexcept;

}  // namespace raven_control::control
