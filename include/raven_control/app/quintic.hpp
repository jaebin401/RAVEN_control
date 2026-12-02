#pragma once

#include "raven_control/app/motion_sources.hpp"

#include <algorithm>

namespace raven_control::app {

// Shared by Teach and scripted motion. Coefficients and samples are in radians.
inline constexpr double DEMO_CLEARANCE_RAD = 2.0 * 3.14159265358979323846 / 180.0;

struct TrajectorySample {
    JointVector position{};
    JointVector velocity{};
    JointVector acceleration{};
};

struct QuinticPolynomial {
    std::array<double, 6> coefficient{};

    [[nodiscard]] double position(double seconds) const
    {
        const auto& c = coefficient;
        return c[0] + seconds * (c[1] + seconds *
               (c[2] + seconds * (c[3] + seconds *
               (c[4] + seconds * c[5]))));
    }

    [[nodiscard]] double velocity(double seconds) const
    {
        const auto& c = coefficient;
        return c[1] + seconds * (2.0 * c[2] + seconds *
               (3.0 * c[3] + seconds *
               (4.0 * c[4] + seconds * 5.0 * c[5])));
    }

    [[nodiscard]] double acceleration(double seconds) const
    {
        const auto& c = coefficient;
        return 2.0 * c[2] + seconds *
               (6.0 * c[3] + seconds *
               (12.0 * c[4] + seconds * 20.0 * c[5]));
    }
};

struct QuinticSegment {
    std::array<QuinticPolynomial, JOINT_NAMES.size()> joints{};
    double duration_seconds = 0.0;

    [[nodiscard]] TrajectorySample sample(double elapsed_seconds) const
    {
        const double seconds = std::clamp(
            elapsed_seconds, 0.0, duration_seconds);
        TrajectorySample result;
        for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
            result.position[index] = joints[index].position(seconds);
            result.velocity[index] = joints[index].velocity(seconds);
            result.acceleration[index] =
                joints[index].acceleration(seconds);
        }
        return result;
    }
};

struct PlannedSegment {
    std::string name;
    QuinticSegment trajectory;
    double hold_seconds = 0.0;
};

QuinticSegment makeRestToRestSegment(const JointVector& start, const JointVector& end,
                                    double duration_seconds);
QuinticSegment makeControlledStopSegment(const TrajectorySample& current, double duration_seconds);
void validatePose(const JointVector& pose, const std::string& pose_name,
                  const safety::JointLimiterMap& limiters, double clearance_rad);
bool segmentIsSafe(const QuinticSegment& segment, const JointBindings& bindings,
                   const safety::JointLimiterMap& limiters, std::string* reason);
void validateSegment(const QuinticSegment& segment, const std::string& name,
                     const JointBindings& bindings, const safety::JointLimiterMap& limiters);
void validateStopEnvelope(const QuinticSegment& motion, double stop_duration_seconds,
                          const std::string& name, const JointBindings& bindings,
                          const safety::JointLimiterMap& limiters);
std::vector<PlannedSegment> buildSafePlan(const TeachSession& session, const JointVector& playback_start,
                                          const JointBindings& bindings,
                                          const safety::JointLimiterMap& limiters);

}  // namespace raven_control::app
