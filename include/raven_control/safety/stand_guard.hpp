#pragma once

#include "raven_control/dynamics/gravity_model.hpp"

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

namespace raven_control::safety {

struct RigidPose {
    dynamics::Vector3 translation{};
    std::array<dynamics::Vector3, 3> rotation{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}};
};

struct StandKinematics {
    std::array<RigidPose, 3> parent_to_joint;
    std::array<dynamics::Vector3, 3> axes;
    std::array<RigidPose, 2> joint_to_link;
};

struct StandBox {
    dynamics::Vector3 center_m{};
    dynamics::Vector3 size_m{};
    double yaw_rad = 0;
};

struct LinkCapsule {
    dynamics::Vector3 a_m{};
    dynamics::Vector3 b_m{};
    double radius_m = 0;
};

struct StandGeometry {
    double table_z_m = 0;
    double required_clearance_m = 0;
    double access_j1_rad = 0;
    std::vector<StandBox> boxes;
    std::array<std::vector<LinkCapsule>, 2> links;
};

struct HomeLeg {
    dynamics::JointVector goal_rad;
    double speed_rad_s;
    bool final_approach;
    double clearance_m=0;
};

struct HomeRoute {
    std::array<HomeLeg, 5> legs{};
    std::size_t count = 0;
};

// Configuration and path certification can run off the control loop. A
// certificate is local to the checker and its immutable measured geometry.
class StandGuard {
public:
    StandGuard(const StandGeometry& geometry, const StandKinematics& kinematics);
    // Only this planner can certify a stand-exempt lift; no general source token exists.
    class HomePlanner {
    public:
        explicit HomePlanner(const StandGuard& guard) : guard_(guard) {}
        [[nodiscard]] std::optional<HomeLeg> lift(const dynamics::JointVector& from,
            const dynamics::JointVector& low, const dynamics::JointVector& high) const noexcept;
    private:
        const StandGuard& guard_;
    };

    [[nodiscard]] double clearance(const dynamics::JointVector& q_rad) const noexcept;
    [[nodiscard]] bool certifies(const dynamics::JointVector& from_rad,
                                 const dynamics::JointVector& to_rad,
                                 std::size_t sample_budget = 4096, double* certified_minimum_m=nullptr) const noexcept;
    // Only the home planner can exempt the stand during a J1-only leg.
    [[nodiscard]] std::optional<HomeRoute> planHome(const dynamics::JointVector& from_rad,
                                                     const dynamics::JointVector& soft_min_rad,
                                                     const dynamics::JointVector& soft_max_rad) const noexcept;
    [[nodiscard]] bool inHomeCorridor(const dynamics::JointVector& q_rad) const noexcept;
    [[nodiscard]] bool certifiesRecoveryJog(const dynamics::JointVector& from,
        const dynamics::JointVector& to) const noexcept;
    [[nodiscard]] double requiredClearanceM() const noexcept { return clearance_m_; }
    [[nodiscard]] double accessJ1Rad() const noexcept { return access_j1_rad_; }

private:
    struct Sphere {
        dynamics::Vector3 center_m;
        double radius_m;
        dynamics::JointVector reach_m;
    };
    struct Box {
        StandBox geometry;
        double cos_yaw;
        double sin_yaw;
    };

    [[nodiscard]] double clearance(const dynamics::JointVector& q_rad, bool check_stand) const noexcept;
    [[nodiscard]] bool certifies(const dynamics::JointVector& from, const dynamics::JointVector& to,
                                 bool check_stand, std::size_t& budget, double* certified_minimum_m=nullptr) const noexcept;
    StandKinematics kinematics_;
    std::vector<Box> boxes_;
    std::array<std::vector<Sphere>, 2> links_;
    dynamics::JointVector reach_m_{};
    double table_z_m_;
    double clearance_m_;
    double access_j1_rad_;
};

}  // namespace raven_control::safety
