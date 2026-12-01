#pragma once

#include "raven_control/dynamics/gravity_model.hpp"

namespace raven_control::control {

struct TrajectoryPoint {
    dynamics::JointVector positions_rad{};
    dynamics::JointVector velocities_rad_s{};
};

class JointTrajectory {
public:
    JointTrajectory(const dynamics::JointVector& start_rad,
                    const dynamics::JointVector& end_rad,
                    const dynamics::JointVector& max_speed_rad_s,
                    double requested_seconds = 0.0);

    [[nodiscard]] TrajectoryPoint sample(double elapsed_s) const noexcept;
    [[nodiscard]] double durationS() const noexcept { return duration_s_; }

private:
    dynamics::JointVector start_rad_;
    dynamics::JointVector end_rad_;
    double duration_s_;
};

// The cursor changes only after every axis's command was accepted. STOP
// reduces progress along the existing path instead of replacing the path.
class TrajectoryCursor {
public:
    struct Tick {
        TrajectoryPoint target;
        double elapsed_s;
        double brake_s;
        double rate;
        bool finished;
    };

    explicit TrajectoryCursor(JointTrajectory path) noexcept : path_(path) {}
    void stop() noexcept { braking_ = true; }
    [[nodiscard]] Tick preview(double control_delta_s) const noexcept;
    void commit(const Tick& accepted) noexcept;

private:
    JointTrajectory path_;
    double elapsed_s_ = 0;
    double brake_s_ = 0;
    bool braking_ = false;
};

}  // namespace raven_control::control
