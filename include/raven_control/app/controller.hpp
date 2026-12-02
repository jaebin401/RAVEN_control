#pragma once

#include "raven_control/app/motion_sources.hpp"

namespace raven_control::app {

class Controller {
public:
    Controller(hal::MotorDriver& driver, control::MitCommandPipeline& pipeline,
               config::MotorRuntimeConfig& config, const JointBindings& bindings,
               const safety::JointLimiterMap& limits, const std::optional<MotionScript>& script);

    void run();
    void saveLogs();

private:
    void processKey(char key);
    void mainKey(char key);
    void handleAngles(char key);
    void runSource(char source);
    void showMenu() const;

    hal::MotorDriver& driver_;
    control::MitCommandPipeline& pipeline_;
    config::MotorRuntimeConfig& config_;
    const JointBindings& bindings_;
    const safety::JointLimiterMap& limits_;
    const std::optional<MotionScript>& script_;
    ControlStates states_{};
    Mode mode_ = Mode::Off;
    std::optional<TeachSession> recording_;
    TeachSession taught_;
    std::optional<char> selected_source_;
    std::optional<std::string> angle_entry_;
    std::vector<SourceLog> logs_;
    bool confirm_off_ = false;
    bool done_ = false;
};

}  // namespace raven_control::app
