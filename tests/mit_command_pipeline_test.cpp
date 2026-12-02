#include "raven_control/control/mit_command_pipeline.hpp"

#include "raven_control/hal/rs02_operation_feedback.hpp"

#ifdef RAVEN_TEST_INTEGRATED_APP
#include "raven_control/app/quintic.hpp"
#include "raven_control/app/terminal.hpp"
#include "raven_control/hal/mit_torque_codec.hpp"
#endif

#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <cstring>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using JointVector = raven_control::dynamics::JointVector;

constexpr std::uint8_t HOST_ID = 0xFD;
constexpr std::uint8_t COMM_OPERATION_FEEDBACK = 2;
constexpr std::uint8_t COMM_OPERATION_CONTROL = 1;
constexpr std::uint8_t COMM_READ_PARAMETER = 17;
constexpr std::uint16_t PARAM_MECHANICAL_POSITION = 0x7019;
constexpr double PI = 3.14159265358979323846;
int failures = 0;

void check(bool condition, const std::string& message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        ++failures;
    }
}

class FakeCanTransport final : public raven_control::hal::CanTransport {
public:
    bool send(const raven_control::hal::CanFrame& frame) override
    {
        sent.push_back(frame);
        return true;
    }

    raven_control::hal::CanReceiveResult receive(
        raven_control::hal::CanFrame& frame,
        std::chrono::milliseconds) override
    {
        if (incoming.empty())
            return raven_control::hal::CanReceiveResult::Timeout;
        frame = incoming.front();
        incoming.pop_front();
        return raven_control::hal::CanReceiveResult::Received;
    }

    std::vector<raven_control::hal::CanFrame> sent;
    std::deque<raven_control::hal::CanFrame> incoming;
};

std::uint16_t encodeSymmetric(double value, double limit)
{
    return static_cast<std::uint16_t>(
        ((value / limit) + 1.0) * 32767.5);
}

void packU16(
    raven_control::hal::CanFrame& frame,
    std::size_t offset,
    std::uint16_t value)
{
    frame.data[offset] = static_cast<std::uint8_t>(value >> 8);
    frame.data[offset + 1] = static_cast<std::uint8_t>(value & 0xFF);
}

raven_control::hal::CanFrame operationFeedback(
    std::uint8_t motor_id,
    double position_rad)
{
    raven_control::hal::CanFrame frame;
    frame.id =
        (std::uint32_t(COMM_OPERATION_FEEDBACK) << 24) |
        (std::uint32_t(2) << 22) |
        (std::uint32_t(motor_id) << 8) |
        HOST_ID;
    frame.dlc = 8;
    packU16(frame, 0, encodeSymmetric(position_rad, 4.0 * PI));
    packU16(
        frame,
        2,
        encodeSymmetric(
            0.0,
            raven_control::hal::RS02_OPERATION_MAX_VELOCITY_RAD_S));
    packU16(
        frame,
        4,
        encodeSymmetric(
            0.0,
            raven_control::hal::RS02_OPERATION_MAX_TORQUE_NM));
    packU16(frame, 6, 250);
    return frame;
}

raven_control::hal::CanFrame positionFeedback(
    std::uint8_t motor_id,
    float position_rad)
{
    raven_control::hal::CanFrame frame;
    frame.id =
        (std::uint32_t(COMM_READ_PARAMETER) << 24) |
        (std::uint32_t(motor_id) << 8) |
        HOST_ID;
    frame.dlc = 8;
    frame.data[0] = static_cast<std::uint8_t>(
        PARAM_MECHANICAL_POSITION & 0xFF);
    frame.data[1] = static_cast<std::uint8_t>(
        PARAM_MECHANICAL_POSITION >> 8);
    std::memcpy(frame.data.data() + 4, &position_rad, sizeof(position_rad));
    return frame;
}

class FixedGravityModel final
    : public raven_control::dynamics::GravityModel {
public:
    JointVector compute(const JointVector& positions) const override
    {
        last_positions = positions;
        return {0.0, 1.0, -0.5};
    }

    mutable JointVector last_positions{};
};

raven_control::config::MotorRuntimeConfig runtimeConfig()
{
    raven_control::config::MotorRuntimeConfig config;
    config.feedback_timeout = std::chrono::milliseconds(250);
    config.gravity_compensation.enabled = true;
    config.gravity_compensation.dry_run = false;
    config.gravity_compensation.scale = 1.0;
    config.gravity_compensation.ramp_duration =
        std::chrono::milliseconds(100);
    config.gravity_compensation.max_joint_torque_nm = {1.0, 2.0, 2.0};
    config.joints = {
        {"shoulder_Joint", 1, 1, 0.0, 1.0, {10.0, 1.0, 1.0}},
        {"upperArm_Joint", 2, 1, 0.0, 1.0, {10.0, 1.0, 1.0}},
        {"foreArm_Joint", 3, 1, 0.0, 1.0, {10.0, 1.0, 1.0}},
    };
    return config;
}

std::vector<raven_control::hal::JointMotorConfig> motorMap()
{
    return {
        {"shoulder_Joint", 1},
        {"upperArm_Joint", 2},
        {"foreArm_Joint", 3},
    };
}

raven_control::safety::JointLimiterMap limiters()
{
    raven_control::safety::JointLimiterMap result;
    for (const auto& joint : motorMap()) {
        raven_control::safety::JointLimitConfig config;
        config.joint_name = joint.joint_name;
        config.confirmed = true;
        config.hard_min_rad = -2.0;
        config.hard_max_rad = 2.0;
        config.soft_margin_rad = 0.1;
        result.emplace(
            config.joint_name,
            raven_control::safety::JointLimiter(config));
    }
    return result;
}

std::uint8_t communicationType(const raven_control::hal::CanFrame& frame)
{
    return static_cast<std::uint8_t>((frame.id >> 24) & 0x1F);
}

void testAddsGravityToEveryJointAndDispatchesOnce()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport, motorMap(), limiters());
    for (std::uint8_t id = 1; id <= 3; ++id)
        transport.incoming.push_back(positionFeedback(id, 0.1F * id));
    driver.poll();
    check(
        driver.enableAll() == raven_control::hal::MotorCommandResult::Sent,
        "pipeline fixture must enable");
    for (std::uint8_t id = 1; id <= 3; ++id)
        transport.incoming.push_back(operationFeedback(id, 0.1 * id));
    driver.poll();

    auto model = std::make_unique<FixedGravityModel>();
    auto* model_ptr = model.get();
    const auto config = runtimeConfig();
    raven_control::control::MitCommandPipeline pipeline(
        driver,
        std::move(model),
        config,
        {"shoulder_Joint", "upperArm_Joint", "foreArm_Joint"});
    const auto start = Clock::now();
    pipeline.reset(start);

    raven_control::control::MitCommandPipeline::Commands commands{};
    for (auto& command : commands) {
        command.target_position_rad = 0.0;
        command.kp = 10.0;
        command.kd = 1.0;
    }
    commands[0].application_feedforward_torque_nm = 0.25;

    transport.sent.clear();
    const auto result = pipeline.send(
        commands,
        start + std::chrono::milliseconds(100));
    check(result.all_sent, "healthy pipeline cycle must send all joints");
    check(!result.feedback_hold, "healthy cycle must not enter hold");
    check(std::abs(result.final_feedforward_torque_nm[0] - 0.25) < 1e-12,
          "application torque must be preserved on J0");
    check(std::abs(result.final_feedforward_torque_nm[1] - 1.0) < 1e-12,
          "gravity torque must be added on J1");
    check(std::abs(result.final_feedforward_torque_nm[2] + 0.5) < 1e-12,
          "gravity torque must be added on J2");
    check(std::abs(model_ptr->last_positions[1] - 0.2) < 0.001,
          "gravity model must receive live joint feedback");

    std::size_t operation_frames = 0;
    for (const auto& frame : transport.sent)
        operation_frames += communicationType(frame) == COMM_OPERATION_CONTROL;
    check(operation_frames == 3,
          "one pipeline cycle must emit one MIT frame per joint");
}

void testStaleFeedbackEntersExistingHalHold()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(),
        HOST_ID,
        std::chrono::milliseconds(20));
    for (std::uint8_t id = 1; id <= 3; ++id)
        transport.incoming.push_back(positionFeedback(id, 0.0F));
    driver.poll();
    check(
        driver.enableAll() == raven_control::hal::MotorCommandResult::Sent,
        "stale fixture must enable");
    for (std::uint8_t id = 1; id <= 3; ++id)
        transport.incoming.push_back(operationFeedback(id, 0.0));
    driver.poll();

    auto config = runtimeConfig();
    config.feedback_timeout = std::chrono::milliseconds(20);
    config.gravity_compensation.enabled = false;
    raven_control::control::MitCommandPipeline pipeline(
        driver,
        std::make_unique<FixedGravityModel>(),
        config,
        {"shoulder_Joint", "upperArm_Joint", "foreArm_Joint"});
    raven_control::control::MitCommandPipeline::Commands commands{};
    for (auto& command : commands) {
        command.kp = 10.0;
        command.kd = 1.0;
    }

    const auto initial = pipeline.send(commands, Clock::now());
    check(initial.all_sent,
          "stale fixture must establish a complete safe command snapshot");
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    const auto result = pipeline.send(commands, Clock::now());
    check(result.feedback_hold,
          "stale feedback must be delegated to HAL Feedback Hold");
}

void testDisabledPositionControlForcesZeroGainsButKeepsGravity()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport, motorMap(), limiters());
    for (std::uint8_t id = 1; id <= 3; ++id)
        transport.incoming.push_back(positionFeedback(id, 0.0F));
    driver.poll();
    check(
        driver.enableAll() == raven_control::hal::MotorCommandResult::Sent,
        "zero-gain fixture must enable");
    for (std::uint8_t id = 1; id <= 3; ++id)
        transport.incoming.push_back(operationFeedback(id, 0.0));
    driver.poll();

    auto config = runtimeConfig();
    config.position_control_enabled = false;
    raven_control::control::MitCommandPipeline pipeline(
        driver,
        std::make_unique<FixedGravityModel>(),
        config,
        {"shoulder_Joint", "upperArm_Joint", "foreArm_Joint"});
    const auto start = Clock::now();
    pipeline.reset(start);

    raven_control::control::MitCommandPipeline::Commands commands{};
    for (auto& command : commands) {
        command.kp = 25.0;
        command.kd = 2.0;
    }

    transport.sent.clear();
    const auto result = pipeline.send(
        commands,
        start + std::chrono::milliseconds(100));
    check(result.all_sent,
          "disabled position control must still dispatch MIT commands");
    check(std::abs(result.final_feedforward_torque_nm[1] - 1.0) < 1e-12,
          "disabled position control must preserve gravity feedforward");
    check(std::abs(result.final_feedforward_torque_nm[2] + 0.5) < 1e-12,
          "disabled position control must preserve all gravity torques");

    std::size_t operation_frames = 0;
    for (const auto& frame : transport.sent) {
        if (communicationType(frame) != COMM_OPERATION_CONTROL)
            continue;
        ++operation_frames;
        check(
            frame.data[4] == 0 && frame.data[5] == 0,
            "disabled position control must encode Kp as zero");
        check(
            frame.data[6] == 0 && frame.data[7] == 0,
            "disabled position control must encode Kd as zero");
    }
    check(operation_frames == 3,
          "zero-gain cycle must emit one MIT frame per joint");
}

#ifdef RAVEN_TEST_INTEGRATED_APP
void testIntegratedSignalHandler()
{
    using raven_control::app::handleSignal;
    using raven_control::app::stop_requested;

    for (const int signal : {SIGINT, SIGTERM}) {
        const auto previous = std::signal(signal, handleSignal);
        check(previous != SIG_ERR, "register integrated stop handler");
        if (previous == SIG_ERR)
            continue;

        stop_requested = 0;
        check(std::raise(signal) == 0 && stop_requested == 1,
              "integrated signal handler requests a stop");
        std::signal(signal, previous);
    }
    stop_requested = 0;
}

void testIntegratedModes()
{
    using namespace std::chrono_literals;
    using namespace raven_control;
    using namespace raven_control::app;
    FakeCanTransport transport;
    auto config = runtimeConfig();
    const auto limits = limiters();
    const auto bindings = bindConfiguredJoints(config);
    hal::MotorDriver driver(transport, app::motorMap(bindings), limits);
    config.position_control_enabled = true;
    control::MitCommandPipeline pipeline(driver, std::make_unique<FixedGravityModel>(),
        config, {JOINT_NAMES[0], JOINT_NAMES[1], JOINT_NAMES[2]});
    config.position_control_enabled = false;

    Mode mode = Mode::Off;
    ControlStates states{};
    const auto readType17 = [&](float q) {
        check(driver.requestMechanicalPositions(), "Type 17 requests sent");
        for (std::uint8_t id = 1; id <= 3; ++id)
            transport.incoming.push_back(positionFeedback(id, q * id));
        driver.poll();
    };
    check(driver.stopAll(), "integration startup stop sent");
    readType17(0.05F);
    auto next_request = Clock::now();
    refreshFeedback(driver, config, Clock::now(), next_request);
    for (const auto& frame : transport.sent)
        check(communicationType(frame) != 1 && communicationType(frame) != 3,
              "OFF sends no MIT or enable frames");

    check(selectPoweredMode(Mode::Feedforward, mode, driver, pipeline, config, bindings, states),
          "type 17 feedback enables FF");
    for (std::uint8_t id = 1; id <= 3; ++id)
        transport.incoming.push_back(operationFeedback(id, 0.18 * id));
    driver.poll();
    const auto measured = readPositions(driver, hal::MotorFeedbackSource::Operation,
                                         config.feedback_timeout, Clock::now());
    check(measured.has_value(), "FF measures the Type 2 angles");
    transport.sent.clear();
    sendMultiControl(pipeline, config, states, Clock::now() + 100ms);
    check(transport.sent.size() == 3, "FF sends exactly three commands");
    const auto previous_gravity = pipeline.lastAppliedFeedforwardTorque();
    check(std::abs(previous_gravity[1]-1.0) < 1e-12 &&
          std::abs(previous_gravity[2]+0.5) < 1e-12, "FF keeps the original gravity model output");
    for (const auto& frame : transport.sent) {
        const auto axis = (frame.id & 255U) - 1;
        check(communicationType(frame) == 1 &&
              frame.data[4] == 0 && frame.data[5] == 0 && frame.data[6] == 0 && frame.data[7] == 0,
              "FF produces zero Kp/Kd on all motor frames");
        check(std::abs(hal::decodeRs02Torque((frame.id >> 8) & 0xffffU) -
                       previous_gravity.at(axis)) < 0.001,
              "transmitted torque agrees with the shared feedforward pipeline");
    }

    const auto checkPositionCommand = [&](const JointVector& expected, const std::string& transition) {
        check(setpoint(states) == expected, transition + " seeds the measured angles");
        transport.sent.clear();
        sendMultiControl(pipeline, config, states, Clock::now() + 100ms);
        check(transport.sent.size() == 3, transition + " sends one command per joint");
        for (const auto& frame : transport.sent) {
            const auto axis = (frame.id & 255U) - 1;
            const auto angle_code = (static_cast<unsigned>(frame.data[0]) << 8) | frame.data[1];
            const auto angle = (angle_code / 32767.5 - 1.0) * (4 * PI);
            check(communicationType(frame) == 1 && std::abs(angle - expected.at(axis)) < 0.001 &&
                  (frame.data[4] || frame.data[5]) && (frame.data[6] || frame.data[7]),
                  transition + " sends the measured POSITION target and configured gains");
        }
    };

    if (!measured)
        return;
    transport.sent.clear();
    check(selectPoweredMode(Mode::Position, mode, driver, pipeline, config, bindings, states),
          "FF to POSITION uses fresh Type 2");
    check(transport.sent.empty(), "FF to POSITION does not re-enable motors");
    checkPositionCommand(*measured, "FF to POSITION");
    check(pipeline.lastAppliedFeedforwardTorque() == previous_gravity, "FF to POSITION keeps gravity");

    check(driver.stopAll(), "stop before OFF to POSITION case");
    mode = Mode::Off;
    readType17(0.07F);
    const auto off_pose = readPositions(driver, hal::MotorFeedbackSource::MechanicalPosition,
                                        config.feedback_timeout, Clock::now());
    check(off_pose.has_value() &&
          selectPoweredMode(Mode::Position, mode, driver, pipeline, config, bindings, states),
          "OFF to POSITION requires and uses fresh Type 17");
    for (std::uint8_t id = 1; id <= 3; ++id)
        transport.incoming.push_back(operationFeedback(id, 0.07 * id));
    driver.poll();
    if (off_pose)
        checkPositionCommand(*off_pose, "OFF to POSITION");
}

void testFeedforwardMatchesLegacyOnWire()
{
    using namespace std::chrono_literals;
    using namespace raven_control;
    using namespace raven_control::app;

    auto original_config = runtimeConfig();
    original_config.position_control_enabled = false;
    auto integrated_config = original_config;
    integrated_config.position_control_enabled = true;
    const auto limits = limiters();
    const auto bindings = bindConfiguredJoints(integrated_config);
    FakeCanTransport original_can, integrated_can;
    hal::MotorDriver original_driver(original_can, app::motorMap(bindings), limits);
    hal::MotorDriver integrated_driver(integrated_can, app::motorMap(bindings), limits);
    const control::MitCommandPipeline::JointNames names{JOINT_NAMES[0], JOINT_NAMES[1], JOINT_NAMES[2]};
    control::MitCommandPipeline original(original_driver, std::make_unique<FixedGravityModel>(),
                                        original_config, names);
    control::MitCommandPipeline integrated(integrated_driver, std::make_unique<FixedGravityModel>(),
                                          integrated_config, names);
    for (auto* can : {&original_can, &integrated_can})
        for (std::uint8_t id = 1; id <= 3; ++id)
            can->incoming.push_back(positionFeedback(id, 0.05F * id));
    original_driver.poll();
    integrated_driver.poll();

    ControlStates states{};
    Mode mode = Mode::Off;
    check(original_driver.enableAll() == hal::MotorCommandResult::Sent, "legacy mode enables");
    check(selectPoweredMode(Mode::Feedforward, mode, integrated_driver, integrated,
                            integrated_config, bindings, states), "raven_main mode 2 enables");

    const auto t0 = Clock::now();
    original.reset(t0);
    integrated.reset(t0);
    control::MitCommandPipeline::Commands legacy_commands{};
    for (std::size_t i = 0; i < legacy_commands.size(); ++i) {
        auto& cmd = legacy_commands[i];
        cmd.target_position_rad = static_cast<float>(0.05F * (i + 1));
        cmd.kp = config::effectivePositionKp(original_config, bindings[i]->position_control.kp);
        cmd.kd = config::effectivePositionKd(original_config, bindings[i]->position_control.kd);
    }
    for (const auto elapsed : {0ms, 25ms, 75ms, 125ms}) {
        if (elapsed > 0ms) {
            for (auto* can : {&original_can, &integrated_can})
                for (std::uint8_t id = 1; id <= 3; ++id)
                    can->incoming.push_back(operationFeedback(id, 0.18 * id));
            original_driver.poll();
            integrated_driver.poll();
        }

        original_can.sent.clear();
        integrated_can.sent.clear();
        const auto legacy_result = original.send(legacy_commands, t0 + elapsed);
        sendMultiControl(integrated, integrated_config, states, t0 + elapsed);
        check(legacy_result.all_sent && original_can.sent.size() == 3 &&
              integrated_can.sent.size() == 3, "legacy and integrated FF each send all three axes");
        for (std::size_t i = 0; i < std::min(original_can.sent.size(), integrated_can.sent.size()); ++i) {
            const auto& a = original_can.sent[i];
            const auto& b = integrated_can.sent[i];
            check(a.id == b.id && a.dlc == b.dlc && a.data == b.data,
                  "legacy and integrated FF send identical bytes at " + std::to_string(elapsed.count()) + " ms");
        }
    }
    check(original.gravityRampFactor() == 1.0 && integrated.gravityRampFactor() == 1.0,
          "both FF paths complete the original gravity ramp");
}

void testIntegratedSourceTargets()
{
    using namespace raven_control;
    using namespace raven_control::app;
    const auto config = runtimeConfig();
    const auto limits = limiters();
    const JointVector home{0.1, -0.2, 0.3};
    const std::array<JointVector, 2> taught{{{0.2,-0.25,0.4}, {0.3,-0.35,0.5}}};
    TeachSession teach;
    for (const auto& pose : taught)
        check(teachKey(teach, ' ', pose, limits) == TeachResult::Recording, "Teach captures with Space");
    check(teachKey(teach, '\n', {}, limits) == TeachResult::Finished, "Teach finishes with Enter");
    const auto plan = buildSafePlan(teach, home, bindConfiguredJoints(config), limits);
    check(plan.size() == 3, "two taught points plus the original return segment");
    if (plan.size() == 3) {
        for (std::size_t i = 0; i < plan.size(); ++i) {
            const auto end = plan[i].trajectory.sample(plan[i].trajectory.duration_seconds);
            const auto& goal = i < taught.size() ? taught[i] : home;
            for (std::size_t j = 0; j < goal.size(); ++j)
                check(std::abs(end.position[j]-goal[j]) < 1e-9, "Teach replays recorded order then start pose");
        }
    }

    ControlStates states{};
    seedTargets(states, home);
    adjustTarget(states, 'w');
    adjustTarget(states, 'e');
    adjustTarget(states, 'r');
    const auto one_degree = PI / 180;
    check(states[0].target_rad == home[0]+one_degree &&
          states[1].target_rad == home[1]-one_degree &&
          states[2].target_rad == home[2]+one_degree, "jog keeps the original 1 degree directions");

    const auto script = loadMotionScript(RAVEN_INTEGRATION_SCRIPT);
    check(script.phases.size() == 11 &&
          std::abs(script.phases.front().target_rad[0] - 30 * one_degree) < 1e-12 &&
          std::abs(script.phases[1].target_rad[0] + 30 * one_degree) < 1e-12,
          "script preserves original phase count, order and targets");
    const auto coordinated = makeCoordinatedPlan(home);
    check(std::abs(coordinated[0].target_rad[0] - (home[0] + 50 * one_degree)) < 1e-12 &&
          std::abs(coordinated[1].target_rad[1] - (home[1] + 0.5 * one_degree)) < 1e-12 &&
          coordinated[2].target_rad == home, "coordinated motion keeps Pose A/B/Home targets");
}
#endif

}  // namespace

int main()
{
    testAddsGravityToEveryJointAndDispatchesOnce();
    testStaleFeedbackEntersExistingHalHold();
    testDisabledPositionControlForcesZeroGainsButKeepsGravity();
#ifdef RAVEN_TEST_INTEGRATED_APP
    testIntegratedSignalHandler();
    testIntegratedModes();
    testFeedforwardMatchesLegacyOnWire();
    testIntegratedSourceTargets();
#endif
    if (failures != 0) {
        std::cerr << failures << " MIT pipeline test(s) failed\n";
        return 1;
    }
    std::cout << "All MIT command pipeline tests passed\n";
    return 0;
}
