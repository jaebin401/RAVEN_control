#include "raven_control/app/controller.hpp"
#include "raven_control/app/terminal.hpp"
#include "raven_control/dynamics/pinocchio_gravity_model.hpp"

#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>

int main(int argc, char* argv[])
{
    using namespace raven_control;
    using namespace raven_control::app;
    if (argc > 5) {
        std::cerr << "Usage: raven_main [can0] [joint_limits.yaml] [motor_config.yaml] [script.yaml]\n";
        return 2;
    }

    std::signal(SIGINT, handleSignal);
    std::signal(SIGTERM, handleSignal);

    try {
        const auto limits_path = std::filesystem::absolute(argc > 2 ? argv[2] : "config/joint_limits.yaml");
        const auto motors_path = std::filesystem::absolute(argc > 3 ? argv[3] : "config/motor_config.yaml");
        auto limits = safety::loadJointLimiters(limits_path.string());
        auto config = config::loadMotorRuntimeConfig(motors_path.string());
        const auto bindings = bindConfiguredJoints(config);
        const auto script = argc > 4 ? std::optional{loadMotionScript(argv[4])} : std::nullopt;
        auto model = std::make_unique<dynamics::PinocchioGravityModel>(config.gravity_compensation.urdf_path);
        std::cout << "Joint limits: " << limits_path << '\n'
                  << "Motor config: " << motors_path << '\n'
                  << "Gravity URDF: " << std::filesystem::absolute(config.gravity_compensation.urdf_path)
                  << '\n';
        TerminalMode terminal;
        hal::CanInterface can(argc > 1 ? argv[1] : "can0");
        hal::MotorDriver driver(can, motorMap(bindings), limits, 0xFD, config.feedback_timeout);
        StopGuard stop_guard(driver);

        // The pipeline copies config. Permit POSITION gains here. The active
        // mode selects the effective gains before a command reaches it.
        config.position_control_enabled = true;
        control::MitCommandPipeline pipeline(driver, std::move(model), config,
            {JOINT_NAMES[0], JOINT_NAMES[1], JOINT_NAMES[2]});
        config.position_control_enabled = false;

        if (!driver.stopAll())
            throw std::runtime_error("Failed to send startup stop");
        Controller controller(driver, pipeline, config, bindings, limits, script);
        controller.run();
        const bool stopped = driver.stopAll();
        if (stopped) {
            stop_guard.release();
            controller.saveLogs();
        }
        if (driver.faultLatched()) {
            std::cerr << "\nSafety fault: " << driver.faultReason() << '\n';
            return 2;
        }
        if (!stopped) {
            std::cerr << "\nFailed to send final stop\n";
            return 1;
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "\nFatal error: " << error.what() << '\n';
        return 1;
    }
}
