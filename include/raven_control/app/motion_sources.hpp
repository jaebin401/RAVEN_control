#pragma once

#include "raven_control/app/multi_control.hpp"
#include "raven_control/logging/motion_logger.hpp"

#include <cstdint>

namespace raven_control::app {

struct TaughtPose {
    std::string name;
    JointVector position_rad{};
    double transition_seconds = 3.0;
    double hold_seconds = 0.7;
};

struct TeachSession {
    std::string name = "one_shot";
    std::uint64_t repeat_count = 1;
    double default_transition_seconds = 3.0;
    double default_hold_seconds = 0.7;
    double return_transition_seconds = 3.0;
    double controlled_stop_seconds = 1.0;
    std::vector<TaughtPose> poses;
};

enum class TeachResult { Recording, Finished, Cancelled };
void printTeachKeys();
TeachResult teachKey(TeachSession& session, char key, const std::optional<JointVector>& positions,
                     const safety::JointLimiterMap& limits);
void printSession(const TeachSession& session);

enum class RepeatMode { Finite, Infinite };
struct MotionPhase {
    std::string name;
    JointVector target_rad{};
    double transition_seconds = 0.0;
    double hold_seconds = 0.0;
};
struct MotionScript {
    std::string name;
    std::size_t declared_phase_count = 0;
    double startup_transition_seconds = 0.0;
    double startup_hold_seconds = 0.0;
    RepeatMode repeat_mode = RepeatMode::Finite;
    std::uint64_t repeat_count = 1;
    double controlled_stop_seconds = 1.0;
    std::vector<MotionPhase> phases;
};

MotionScript loadMotionScript(const std::string& path);

struct SourceLog {
    std::string prefix;
    logging::MotionLogger logger;
};

struct SourceContext {
    hal::MotorDriver& driver;
    const config::MotorRuntimeConfig& config;
    const JointBindings& bindings;
    const safety::JointLimiterMap& limits;
    control::MitCommandPipeline& pipeline;
    std::vector<SourceLog>& logs;
    std::optional<char> next_mode;

    std::optional<char> readMotionKey();
};

void saveSourceLogs(std::vector<SourceLog>& logs);

struct CoordinatedPose {
    const char* name;
    JointVector target_rad;
};
std::array<CoordinatedPose, 3> makeCoordinatedPlan(const JointVector& home);

enum class SourceResult { Complete, Stopped, FeedbackHold, Rejected };
SourceResult playTeach(SourceContext& context, const TeachSession& session, JointVector& current);
SourceResult playScript(SourceContext& context, const MotionScript& script, JointVector& current);
SourceResult playCoordinated(SourceContext& context, JointVector& current);

}  // namespace raven_control::app
