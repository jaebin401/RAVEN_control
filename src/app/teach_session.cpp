#include "raven_control/app/quintic.hpp"

#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace raven_control::app {

void printTeachKeys()
{
    std::cout << "\nTeach mode\n"
              << "SPACE: capture the current calibrated joint pose\n"
              << "X or Backspace: delete the last pose\n"
              << "C: clear every captured pose\n"
              << "ENTER: finish this in-memory teaching session\n"
              << "Q: cancel and discard every captured pose\n" << std::flush;
}

TeachResult teachKey(TeachSession& session, char key, const std::optional<JointVector>& positions,
                     const safety::JointLimiterMap& limiters)
{
    if (key == 'q' || key == 'Q')
        return TeachResult::Cancelled;
    if (key == 'c' || key == 'C') {
        session.poses.clear();
        std::cout << "\nCleared every taught pose\n";
        return TeachResult::Recording;
    }
    if (key == 'x' || key == 'X' || key == '\b' ||
        static_cast<unsigned char>(key) == 127U) {
        if (!session.poses.empty()) {
            std::cout << "\nDeleted " << session.poses.back().name
                      << '\n';
            session.poses.pop_back();
        } else {
            std::cout << "\nNo taught pose to delete\n";
        }
        return TeachResult::Recording;
    }
    if (key == '\r' || key == '\n') {
        if (session.poses.empty()) {
            std::cout << "\nCapture at least one pose before ENTER.\n";
            return TeachResult::Recording;
        }
        return TeachResult::Finished;
    }
    if (key == ' ') {
        try {
            if (!positions)
                throw std::runtime_error("Fresh joint feedback is unavailable");
            const JointVector& position = *positions;
            validatePose(
                position,
                "Captured taught pose",
                limiters,
                DEMO_CLEARANCE_RAD);
            TaughtPose pose;
            std::ostringstream name;
            name << "pose_" << std::setfill('0') << std::setw(2)
                 << session.poses.size() + 1;
            pose.name = name.str();
            pose.position_rad = position;
            pose.transition_seconds =
                session.default_transition_seconds;
            pose.hold_seconds = session.default_hold_seconds;
            session.poses.push_back(std::move(pose));
            std::cout << "\nCaptured " << session.poses.back().name
                      << '\n';
        } catch (const std::exception& error) {
            std::cout << "\nCapture rejected: " << error.what() << '\n';
        }
    }
    return TeachResult::Recording;
}

void printSession(const TeachSession& session)
{
    std::cout
        << "\nIn-memory taught poses: " << session.poses.size() << '\n'
        << "Playback: one cycle\n"
        << "Natural completion: return to execution-time start pose\n"
        << std::fixed << std::setprecision(1);
    for (std::size_t pose_index = 0;
         pose_index < session.poses.size();
         ++pose_index) {
        const TaughtPose& pose = session.poses[pose_index];
        std::cout << "  " << (pose_index + 1) << ". " << pose.name
                  << " | ";
        for (std::size_t index = 0; index < JOINT_NAMES.size(); ++index) {
            std::cout << JOINT_NAMES[index] << '='
                      << radiansToDegrees(pose.position_rad[index])
                      << " deg";
            if (index + 1 < JOINT_NAMES.size())
                std::cout << " | ";
        }
        std::cout << " | move=" << pose.transition_seconds
                  << " s hold=" << pose.hold_seconds << " s\n";
    }
}

}  // namespace raven_control::app
