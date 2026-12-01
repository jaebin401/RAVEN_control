#include "raven_control/control/mit_command_pipeline.hpp"

#include "raven_control/hal/mit_torque_codec.hpp"
#include "raven_control/hal/rs02_operation_feedback.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <cstring>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <string>
#include <stdexcept>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using JointVector = raven_control::dynamics::JointVector;
using raven_control::control::MitCommandPipeline;
using raven_control::control::MitCommandPipelineResult;
using raven_control::hal::CanFrame;
using raven_control::hal::MotorCommandResult;
using namespace std::chrono_literals;

constexpr std::uint8_t HOST_ID = 0xFD;
constexpr std::uint8_t COMM_OPERATION_FEEDBACK = 2;
constexpr std::uint8_t COMM_OPERATION_CONTROL = 1;
constexpr std::uint8_t COMM_STOP = 4;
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
        if (on_send)
            on_send(frame);
        const auto type = (frame.id >> 24) & 0x1F;
        return type != COMM_OPERATION_CONTROL || (frame.id & 0xFF) != fail_mit_motor;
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

    std::function<void(const CanFrame&)> on_send;
    std::uint8_t fail_mit_motor = 0;
    std::vector<CanFrame> sent;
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
        ++compute_count;
        if (throw_on_compute)
            throw std::runtime_error("gravity model must not be called during Hold");
        last_positions = positions;
        return {0.0, 1.0, -0.5};
    }

    bool throw_on_compute = false;
    mutable unsigned compute_count = 0;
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

std::uint8_t motorId(const CanFrame& frame)
{
    return static_cast<std::uint8_t>(frame.id & 0xFF);
}

double wireTorqueNm(const CanFrame& frame)
{
    return raven_control::hal::decodeRs02Torque(
        static_cast<std::uint16_t>((frame.id >> 8) & 0xFFFF));
}

std::uint16_t wireVelocity(const CanFrame& frame)
{
    return (std::uint16_t(frame.data[2]) << 8) | frame.data[3];
}

void checkTorqueDispatch(
    const MitCommandPipelineResult& result,
    const std::vector<CanFrame>& frames,
    const JointVector& requested_torque_nm)
{
    for (const auto& frame : frames) {
        if (communicationType(frame) != COMM_OPERATION_CONTROL)
            continue;
        const std::size_t i = motorId(frame) - 1;
        check(result.transmitted[i], "result must mark each written frame");
        check(result.final_feedforward_torque_nm[i] == wireTorqueNm(frame),
              "torque reported by pipeline must equal its written frame");
        check(std::abs(wireTorqueNm(frame) - requested_torque_nm[i]) < 0.00052,
              "wire torque must be within one RS02 quantization step");
    }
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
    checkTorqueDispatch(result, transport.sent, {0.25, 1.0, -0.5});
    check(std::abs(model_ptr->last_positions[1] - 0.2) < 0.001,
          "gravity model must receive live joint feedback");

    std::size_t operation_frames = 0;
    for (const auto& frame : transport.sent)
        operation_frames += communicationType(frame) == COMM_OPERATION_CONTROL;
    check(operation_frames == 3,
          "one pipeline cycle must emit one MIT frame per joint");
}

std::vector<raven_control::hal::JointMotorConfig> holdMotorMap()
{
    auto map = motorMap();
    map[1].position_sign = -1;
    map[1].joint_to_motor_ratio = 2.0;
    return map;
}

struct HoldFixture {
    Clock::time_point now{1s};
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver{
        transport, holdMotorMap(), limiters(), HOST_ID, 20ms,
        [this] { return now; }};
    FixedGravityModel* gravity = nullptr;
    MitCommandPipeline pipeline{
        driver, makeGravity(), makeConfig(),
        {"shoulder_Joint", "upperArm_Joint", "foreArm_Joint"}};
    MitCommandPipeline::Commands original{};
    MitCommandPipeline::Commands replacement{};
    std::vector<CanFrame> snapshot;

    HoldFixture()
    {
        for (std::uint8_t id = 1; id <= 3; ++id)
            transport.incoming.push_back(positionFeedback(id, 0.0F));
        driver.poll();
        check(driver.enableAll() == MotorCommandResult::Sent, "Hold fixture enable");
        for (std::uint8_t id = 1; id <= 3; ++id)
            transport.incoming.push_back(operationFeedback(id, 0.0));
        driver.poll();

        for (std::size_t i = 0; i < original.size(); ++i) {
            original[i] = {0.1 * (i + 1), 0.2, 10.0 + i, 0.5 + i, 0.2 * (i + 1)};
            replacement[i] = {-0.1 * (i + 1), -0.3, 20.0 + i, 1.0 + i, -0.3 * (i + 1)};
        }
        transport.sent.clear();
        check(pipeline.send(original, now).all_sent, "Hold fixture snapshot");
        snapshot = transport.sent;
        transport.sent.clear();
    }

    std::unique_ptr<FixedGravityModel> makeGravity()
    {
        auto model = std::make_unique<FixedGravityModel>();
        gravity = model.get();
        return model;
    }

    static raven_control::config::MotorRuntimeConfig makeConfig()
    {
        auto config = runtimeConfig();
        config.feedback_timeout = 20ms;
        config.joints[1].position_sign = -1;
        config.joints[1].joint_to_motor_ratio = 2.0;
        return config;
    }
};

void checkHoldFrames(
    const HoldFixture& fixture,
    const MitCommandPipelineResult& result,
    const std::vector<CanFrame>& previous,
    std::size_t new_frames)
{
    const auto& frames = fixture.transport.sent;
    check(result.feedback_hold && !result.all_sent && result.error.empty(),
          "cycle must report Hold instead of a normal send or failure");
    check(frames.size() == 3 && previous.size() == 3,
          "Hold cycle must have exactly three frames");
    if (frames.size() != 3 || previous.size() != 3)
        return;

    for (std::size_t i = 0; i < frames.size(); ++i) {
        const auto& frame = frames[i];
        check(communicationType(frame) == COMM_OPERATION_CONTROL &&
              motorId(frame) == i + 1, "Hold must send once for each joint in order");
        check(result.transmitted[i], "Hold must report all written frames");
        const double joint_torque_nm = i == 1
            ? -2.0 * wireTorqueNm(frame) : wireTorqueNm(frame);
        check(result.final_feedforward_torque_nm[i] == joint_torque_nm,
              "reported joint torque must match encoded motor torque and calibration");
        check(fixture.pipeline.lastAppliedFeedforwardTorque()[i] == joint_torque_nm,
              "last applied torque must match the most recent frame for each joint");

        if (i < new_frames) {
            check(result.motor_results[i] == MotorCommandResult::Sent &&
                  frame.id != previous[i].id, "joint before Hold must receive new torque");
            continue;
        }
        auto expected_data = previous[i].data;
        expected_data[2] = 0x7F;
        expected_data[3] = 0xFF;
        check(frame.id == previous[i].id && frame.data == expected_data &&
              wireVelocity(frame) == 32767 &&
              result.motor_results[i] == MotorCommandResult::FeedbackHold,
              "Hold must preserve that joint's position, gains and torque with zero speed");
    }
}

void testH1HoldStartsOnFirstJoint()
{
    HoldFixture fixture;
    fixture.now += 21ms;
    const auto result = fixture.pipeline.send(fixture.replacement, fixture.now);
    checkHoldFrames(fixture, result, fixture.snapshot, 0);
}

void testH2HoldStartsMidCycle()
{
    for (const std::size_t new_frames : {1, 2}) {
        HoldFixture fixture;
        std::size_t attempts = 0;
        fixture.transport.on_send = [&](const CanFrame&) {
            if (++attempts == new_frames)
                fixture.now += 21ms;
        };
        const auto result = fixture.pipeline.send(fixture.replacement, fixture.now);
        checkHoldFrames(fixture, result, fixture.snapshot, new_frames);

        const auto last_frames = fixture.transport.sent;
        fixture.transport.sent.clear();
        fixture.transport.on_send = {};
        const auto next = fixture.pipeline.send(fixture.original, fixture.now);
        checkHoldFrames(fixture, next, last_frames, 0);
    }
}

void testH3LatchedHoldBypassesValidationAndGravity()
{
    HoldFixture fixture;
    fixture.now += 21ms;
    check(fixture.pipeline.send(fixture.replacement, fixture.now).feedback_hold,
          "Hold must latch before testing malformed commands");

    // Fresh feedback allows gravity computation if the Hold guard regresses.
    for (std::uint8_t id = 1; id <= 3; ++id)
        fixture.transport.incoming.push_back(operationFeedback(id, 0.0));
    fixture.driver.poll();
    const auto compute_count = fixture.gravity->compute_count;
    fixture.gravity->throw_on_compute = true;
    for (const bool invalid_command : {true, false, true}) {
        auto commands = fixture.replacement;
        if (invalid_command)
            commands[1].target_position_rad = std::numeric_limits<double>::quiet_NaN();
        fixture.transport.sent.clear();
        const auto result = fixture.pipeline.send(commands, fixture.now);
        checkHoldFrames(fixture, result, fixture.snapshot, 0);
        check(fixture.gravity->compute_count == compute_count,
              "latched Hold must never invoke the gravity model");
        fixture.now += 1ms;
    }
}

void testH4HoldWriteFailureStopsAll()
{
    for (std::uint8_t failed_id = 1; failed_id <= 3; ++failed_id) {
        HoldFixture fixture;
        fixture.now += 21ms;
        check(fixture.pipeline.send(fixture.replacement, fixture.now).feedback_hold,
              "Hold must latch before testing write failure");
        fixture.transport.sent.clear();
        fixture.transport.fail_mit_motor = failed_id;
        const auto result = fixture.pipeline.send(fixture.replacement, fixture.now);

        check(fixture.driver.faultLatched() && !fixture.driver.isEnabled(),
              "Hold write failure must latch a stop fault");
        check(!result.feedback_hold && !result.all_sent && !result.error.empty() &&
              result.motor_results[failed_id - 1] == MotorCommandResult::CanWriteFailure,
              "write failure must not be reported as successful Hold");
        std::array<unsigned, 3> stop_attempts{};
        unsigned mit_attempts = 0;
        for (const auto& frame : fixture.transport.sent) {
            if (communicationType(frame) == COMM_OPERATION_CONTROL)
                ++mit_attempts;
            if (communicationType(frame) == COMM_STOP)
                ++stop_attempts[motorId(frame) - 1];
        }
        check(mit_attempts == failed_id &&
              stop_attempts == std::array<unsigned, 3>{1, 1, 1},
              "Hold must stop issuing MIT commands on failure and attempt every stop");
        for (std::size_t i = 0; i < result.transmitted.size(); ++i) {
            check(result.transmitted[i] == (i + 1 < failed_id),
                  "failed and unsent axes must not be reported as transmitted");
            if (i + 1 > failed_id) {
                check(result.motor_results[i] == MotorCommandResult::NotAttempted,
                      "axes after the failed write must not report success");
            }
        }
    }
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
    checkTorqueDispatch(result, transport.sent, {0.0, 1.0, -0.5});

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

}  // namespace

int main()
{
    testAddsGravityToEveryJointAndDispatchesOnce();
    testH1HoldStartsOnFirstJoint();
    testH2HoldStartsMidCycle();
    testH3LatchedHoldBypassesValidationAndGravity();
    testH4HoldWriteFailureStopsAll();
    testDisabledPositionControlForcesZeroGainsButKeepsGravity();
    if (failures != 0) {
        std::cerr << failures << " MIT pipeline test(s) failed\n";
        return 1;
    }
    std::cout << "All MIT command pipeline tests passed\n";
    return 0;
}
