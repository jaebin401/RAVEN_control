#include "raven_control/safety/stand_guard.hpp"
#include "raven_control/runtime/robot_state.hpp"

#if RAVEN_TEST_PINOCCHIO
#include "raven_control/dynamics/pinocchio_gravity_model.hpp"
#endif

#include <cmath>
#include <iostream>
#include <random>
#include <stdexcept>

namespace {

using namespace raven_control;
using namespace raven_control::safety;
using dynamics::JointVector;
using runtime::radians_per_degree;

JointVector degrees(double j0, double j1, double j2)
{
    return {j0*radians_per_degree, j1*radians_per_degree, j2*radians_per_degree};
}

StandGeometry simulatedStand()
{
    StandGeometry stand;
    stand.required_clearance_m = 0.035;
    stand.access_j1_rad = -30*radians_per_degree;
    stand.boxes.push_back({{-0.18, 0, 0.0405}, {0.06, 0.08, 0.081}, 0});
    stand.links[0].push_back({{0,-0.027,0}, {-0.235,-0.027,0}, 0.050});
    stand.links[1].push_back({{0,-0.027,0.020}, {0.180,-0.027,0.040}, 0.070});
    return stand;
}

StandKinematics fixtureKinematics()
{
    StandKinematics kinematics{};
    kinematics.parent_to_joint[0].translation = {0,0,0.0504};
    kinematics.parent_to_joint[1].translation = {0,0.027,0.070};
    kinematics.parent_to_joint[2].translation = {-0.225,-0.000025,-0.000075};
    kinematics.axes = {{{0,0,-1}, {0,-1,0}, {0,-1,0}}};
    return kinematics;
}

void check(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

void testPaths(const StandGuard& guard)
{
    const JointVector points[]{degrees(0,-30,0), degrees(25,-45,30),
        degrees(-25,-45,30), degrees(0,-55,60), degrees(0,-30,0)};
    for (std::size_t i = 1; i < std::size(points); ++i)
        check(guard.certifies(points[i-1], points[i]), "approved showcase segment");
    check(!guard.certifies(points[0], points[1], 0), "exhausted budget fails closed");
    check(!guard.certifies({}, degrees(30,0,0)), "home is not a general stand exemption");
    check(guard.clearance(degrees(0,-170,30)) < 0, "table intersection rejected");
    const auto a = degrees(60,-5,20), b = degrees(-60,-5,20);
    check(guard.clearance(a) >= 0.035 && guard.clearance(b) >= 0.035 &&
          !guard.certifies(a, b), "safe endpoints do not certify mid-segment interference");
    check(guard.inHomeCorridor({}) && !guard.inHomeCorridor(degrees(4,-20,0)),
          "home corridor is narrow on J0 and J2");
    const JointVector low{-2.965467,-3.37,-0.07}, high{2.965467, 0.07, 3.37};
    for (const auto& start : {degrees(40,-10,30), degrees(25,-45,30), degrees(2,-1,0)}) {
        const auto home = guard.planHome(start, low, high);
        check(home && home->count >= 3, "home route certified for approved start");
        const auto& last = home->legs[home->count-1];
        check(last.final_approach && last.speed_rad_s == 0.08 &&
              last.goal_rad == JointVector{}, "home ends with slow J1 approach");
    }
    check(!guard.planHome(degrees(0,-170,30),low,high), "no home route from intersecting pose");

}

}  // namespace

int main(int argc, char** argv)
{
    try {
        const StandGuard guard(simulatedStand(), fixtureKinematics());
        testPaths(guard);
#if RAVEN_TEST_PINOCCHIO
        check(argc == 2, "URDF fixture path required");
        dynamics::PinocchioGravityModel model(argv[1]);
        const StandGuard actual(simulatedStand(), model.standKinematics());
        testPaths(actual);
        check(std::abs(actual.clearance(degrees(25,-45,30)) -
              guard.clearance(degrees(25,-45,30))) < 1e-9, "URDF and fixture kinematics differ");
#else
        (void)argc;
        (void)argv;
#endif
        constexpr unsigned seed = 20261202;
        std::mt19937 rng(seed);
        for (unsigned trial = 0; trial < 100; ++trial) {
            const auto angle = [&](int lo, unsigned range) {
                return lo + static_cast<int>(rng() % range);
            };
            const auto a = degrees(angle(-65,131), angle(-100,99), angle(0,100));
            const auto b = degrees(angle(-65,131), angle(-100,99), angle(0,100));
            if (!guard.certifies(a, b))
                continue;
            for (unsigned sample = 0; sample <= 500; ++sample) {
                JointVector q;
                for (std::size_t i = 0; i < q.size(); ++i)
                    q[i] = a[i] + (b[i]-a[i])*sample/500.0;
                check(guard.clearance(q) >= guard.requiredClearanceM(), "certificate missed a sampled collision");
            }
        }
        std::cout << "Stand certificate seed " << seed << '\n';
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
