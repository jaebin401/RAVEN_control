#include "raven_control/hal/motor_driver.hpp"

#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <deque>
#include <iostream>
#include <limits>
#include <string>
#include <utility>
#include <vector>

namespace {

using raven_control::hal::CanReceiveResult;
using raven_control::hal::FaultResetResult;
using raven_control::hal::MotorCommandResult;
using raven_control::hal::MotorDriver;
using raven_control::hal::MotorFeedbackSource;
using namespace std::chrono_literals;

constexpr std::uint8_t HOST_ID = 0xFD;
constexpr std::uint8_t COMM_OPERATION_CONTROL = 1;
constexpr std::uint8_t COMM_OPERATION_FEEDBACK = 2;
constexpr std::uint8_t COMM_ENABLE = 3;
constexpr std::uint8_t COMM_STOP = 4;
constexpr std::uint8_t COMM_READ_PARAMETER = 17;
constexpr std::uint16_t PARAM_MECHANICAL_POSITION = 0x7019;
constexpr std::uint16_t PARAM_BUS_VOLTAGE = 0x701C;
constexpr double PI = 3.14159265358979323846;

int failures = 0;

void check(bool condition, const std::string& message)
{
    if (!condition) {
        std::cerr << "FAIL: " << message << '\n';
        ++failures;
    }
}

std::uint8_t communicationType(
    const raven_control::hal::CanFrame& frame)
{
    return static_cast<std::uint8_t>((frame.id >> 24) & 0x1F);
}

class FakeCanTransport final
    : public raven_control::hal::CanTransport {
public:
    bool send(const raven_control::hal::CanFrame& frame) override
    {
        sent.push_back(frame);
        return send_success &&
            (communicationType(frame) != COMM_STOP ||
             (frame.id & 0xFF) != fail_stop_motor);
    }

    raven_control::hal::CanSendResult sendDetailed(const raven_control::hal::CanFrame& frame) override
    {
        if (communicationType(frame) == COMM_OPERATION_CONTROL && mit_failure) {
            sent.push_back(frame);
            return *mit_failure;
        }
        return CanTransport::sendDetailed(frame);
    }

    std::optional<raven_control::hal::CanSendResult> mit_failure;

    raven_control::hal::CanReceiveResult receive(
        raven_control::hal::CanFrame& frame,
        std::chrono::milliseconds) override
    {
        if (receive_error)
            return CanReceiveResult::Error;
        if (incoming.empty())
            return raven_control::hal::CanReceiveResult::Timeout;
        frame = incoming.front();
        incoming.pop_front();
        return raven_control::hal::CanReceiveResult::Received;
    }

    bool send_success = true;
    bool receive_error = false;
    std::uint8_t fail_stop_motor = 0;
    std::vector<raven_control::hal::CanFrame> sent;
    std::deque<raven_control::hal::CanFrame> incoming;
};

std::vector<raven_control::hal::JointMotorConfig> motorMap()
{
    return {
        {"joint_1", 1},
        {"joint_2", 2},
        {"joint_3", 3},
    };
}

raven_control::safety::JointLimiterMap limiters(bool confirmed)
{
    raven_control::safety::JointLimiterMap result;
    for (const auto& motor : motorMap()) {
        raven_control::safety::JointLimitConfig config;
        config.joint_name = motor.joint_name;
        config.confirmed = confirmed;
        config.hard_min_rad = -1.0;
        config.hard_max_rad = 1.0;
        config.soft_margin_rad = 0.1;
        result.emplace(
            config.joint_name,
            raven_control::safety::JointLimiter(config));
    }
    return result;
}

std::uint16_t decodeUnsignedU16(
    const raven_control::hal::CanFrame& frame,
    std::size_t offset)
{
    return
        (std::uint16_t(frame.data[offset]) << 8) |
        std::uint16_t(frame.data[offset + 1]);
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
    frame.data[0] =
        static_cast<std::uint8_t>(
            PARAM_MECHANICAL_POSITION & 0xFF);
    frame.data[1] =
        static_cast<std::uint8_t>(
            PARAM_MECHANICAL_POSITION >> 8);
    std::memcpy(
        frame.data.data() + 4,
        &position_rad,
        sizeof(position_rad));
    return frame;
}

raven_control::hal::CanFrame busVoltageFeedback(
    std::uint8_t motor_id,
    float voltage_v)
{
    raven_control::hal::CanFrame frame;
    frame.id =
        (std::uint32_t(COMM_READ_PARAMETER) << 24) |
        (std::uint32_t(motor_id) << 8) |
        HOST_ID;
    frame.dlc = 8;
    frame.data[0] = static_cast<std::uint8_t>(
        PARAM_BUS_VOLTAGE & 0xFF);
    frame.data[1] = static_cast<std::uint8_t>(
        PARAM_BUS_VOLTAGE >> 8);
    std::memcpy(
        frame.data.data() + 4,
        &voltage_v,
        sizeof(voltage_v));
    return frame;
}

std::uint16_t encodeSymmetric(double value, double absolute_limit)
{
    return static_cast<std::uint16_t>(
        ((value / absolute_limit) + 1.0) * 32767.5);
}

void packU16BigEndian(
    raven_control::hal::CanFrame& frame,
    std::size_t offset,
    std::uint16_t value)
{
    frame.data[offset] = static_cast<std::uint8_t>(value >> 8);
    frame.data[offset + 1] =
        static_cast<std::uint8_t>(value & 0xFF);
}

raven_control::hal::CanFrame operationFeedback(
    std::uint8_t motor_id,
    double position_rad,
    double velocity_rad_s,
    double torque_nm,
    double temperature_celsius,
    std::uint8_t fault_flags = 0,
    std::uint8_t mode_state = 2)
{
    raven_control::hal::CanFrame frame;
    frame.id =
        (std::uint32_t(COMM_OPERATION_FEEDBACK) << 24) |
        (std::uint32_t(mode_state & 0x03) << 22) |
        (std::uint32_t(fault_flags & 0x3F) << 16) |
        (std::uint32_t(motor_id) << 8) |
        HOST_ID;
    frame.dlc = 8;
    packU16BigEndian(
        frame,
        0,
        encodeSymmetric(position_rad, 4.0 * PI));
    packU16BigEndian(
        frame,
        2,
        encodeSymmetric(
            velocity_rad_s,
            raven_control::hal::RS02_OPERATION_MAX_VELOCITY_RAD_S));
    packU16BigEndian(
        frame,
        4,
        encodeSymmetric(
            torque_nm,
            raven_control::hal::RS02_OPERATION_MAX_TORQUE_NM));
    packU16BigEndian(
        frame,
        6,
        static_cast<std::uint16_t>(temperature_celsius * 10.0));
    return frame;
}

void queueHealthyFeedback(FakeCanTransport& transport)
{
    transport.incoming.push_back(positionFeedback(1, 0.0F));
    transport.incoming.push_back(positionFeedback(2, 0.1F));
    transport.incoming.push_back(positionFeedback(3, -0.1F));
}

raven_control::hal::CanFrame statusFeedback(
    std::uint8_t id, std::uint8_t mode, std::uint8_t flags = 0,
    double position_rad = 0.0)
{
    return operationFeedback(id, position_rad, 0.0, 0.0, 30.0, flags, mode);
}

void queueStatus(FakeCanTransport& transport, std::uint8_t mode)
{
    for (std::uint8_t id = 1; id <= 3; ++id)
        transport.incoming.push_back(statusFeedback(id, mode));
}

struct DriverFixture {
    MotorDriver::Clock::time_point now{1s};
    FakeCanTransport transport;
    MotorDriver driver;

    explicit DriverFixture(std::chrono::milliseconds feedback_timeout = 250ms)
        : driver(transport, motorMap(), limiters(true), HOST_ID,
                 feedback_timeout, [this] { return now; })
    {
        queueHealthyFeedback(transport);
        driver.poll();
    }

    void enable()
    {
        check(driver.enableAll() == MotorCommandResult::Sent, "fixture enable");
        transport.sent.clear();
    }

    void enterRun()
    {
        queueStatus(transport, 2);
        driver.poll();
        check(driver.allRunConfirmed(), "fixture all joints Run");
    }

    void latchFault()
    {
        enable();
        transport.incoming.push_back(statusFeedback(1, 2, 1));
        driver.poll();
        check(driver.faultLatched() && !driver.isEnabled(), "fixture fault");
        transport.sent.clear();
    }

    void queueResetAndPositions()
    {
        queueStatus(transport, 0);
        queueHealthyFeedback(transport);
    }
};

double decodePosition(
    const raven_control::hal::CanFrame& frame)
{
    const std::uint16_t encoded =
        (std::uint16_t(frame.data[0]) << 8) |
        std::uint16_t(frame.data[1]);
    return ((static_cast<double>(encoded) / 65535.0) * 2.0 - 1.0) *
           (4.0 * PI);
}

double decodeVelocity(
    const raven_control::hal::CanFrame& frame)
{
    const std::uint16_t encoded = decodeUnsignedU16(frame, 2);
    return ((static_cast<double>(encoded) / 65535.0) * 2.0 - 1.0) *
           raven_control::hal::RS02_OPERATION_MAX_VELOCITY_RAD_S;
}

double decodeTorque(
    const raven_control::hal::CanFrame& frame)
{
    const std::uint16_t encoded =
        static_cast<std::uint16_t>((frame.id >> 8) & 0xFFFF);
    return ((static_cast<double>(encoded) / 65535.0) * 2.0 - 1.0) *
           raven_control::hal::RS02_OPERATION_MAX_TORQUE_NM;
}

std::size_t countFrames(
    const FakeCanTransport& transport,
    std::uint8_t type)
{
    std::size_t count = 0;
    for (const auto& frame : transport.sent) {
        if (communicationType(frame) == type)
            ++count;
    }
    return count;
}

void testEnableRequiresConfirmedLimits()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(false));
    queueHealthyFeedback(transport);
    driver.poll();

    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::UnconfirmedLimits,
        "enable must be rejected while limits are unconfirmed");
    check(countFrames(transport, COMM_ENABLE) == 0,
          "unconfirmed limits must not emit enable frames");
}

void testTargetIsClampedBeforeCanWrite()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy, confirmed joints must enable");

    transport.sent.clear();
    const auto result =
        driver.sendMitCommand(
            "joint_1", 2.0, 1.0, 40.0, 5.0, 0.0);

    check(
        result ==
            raven_control::hal::MotorCommandResult::TargetClamped,
        "out-of-soft-range command must report clamping");
    check(transport.sent.size() == 1,
          "clamped target must emit exactly one operation frame");
    if (transport.sent.size() == 1) {
        check(
            communicationType(transport.sent.front()) ==
                COMM_OPERATION_CONTROL,
            "clamped target must use operation-control frame");
        check(
            std::abs(
                decodePosition(transport.sent.front()) - 0.9) <
                0.001,
            "CAN frame must contain the clamped soft maximum");
    }
}

void testOfficialGainEncoding()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy joints must enable before gain encoding test");
    transport.sent.clear();

    check(
        driver.sendMitCommand(
            "joint_1",
            0.0,
            0.0,
            50.0,
            0.5,
            8.5) ==
            raven_control::hal::MotorCommandResult::Sent,
        "valid RS02 gains must be sent");
    check(transport.sent.size() == 1,
          "gain test must emit exactly one frame");
    if (transport.sent.size() == 1) {
        check(
            decodeUnsignedU16(transport.sent.front(), 4) == 6553,
            "Kp must be encoded against the official 0..500 range");
        check(
            decodeUnsignedU16(transport.sent.front(), 6) == 6553,
            "Kd must be encoded against the official 0..5 range");
        check(
            std::abs(decodeTorque(transport.sent.front()) - 8.5) <
                0.001,
            "feedforward torque must use the official -17..17 N.m range");
    }
}

void testPositionCalibration()
{
    FakeCanTransport transport;
    auto map = motorMap();
    map[0].position_sign = -1;
    map[0].joint_zero_at_motor_rad = 0.5;
    map[0].joint_to_motor_ratio = 2.0;

    raven_control::hal::MotorDriver driver(
        transport,
        map,
        limiters(true));
    transport.incoming.push_back(positionFeedback(1, 0.3F));
    transport.incoming.push_back(positionFeedback(2, 0.1F));
    transport.incoming.push_back(positionFeedback(3, -0.1F));
    driver.poll();

    const auto feedback = driver.feedback("joint_1");
    check(feedback && std::abs(feedback->position_rad - 0.1) < 1e-6,
          "motor feedback must be converted into joint coordinates");
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "calibrated joints must enable with valid joint feedback");
    transport.sent.clear();

    check(
        driver.sendMitCommand(
            "joint_1",
            0.2,
            0.25,
            8.0,
            0.15,
            1.2) ==
            raven_control::hal::MotorCommandResult::Sent,
        "calibrated joint target must be accepted");
    check(transport.sent.size() == 1,
          "calibrated target must emit exactly one frame");
    if (transport.sent.size() == 1) {
        check(
            std::abs(
                decodePosition(transport.sent.front()) - 0.1) <
                0.001,
            "joint target must be converted into motor coordinates");
        check(
            std::abs(
                decodeVelocity(transport.sent.front()) + 0.5) <
                0.002,
            "joint velocity must be converted into motor coordinates");
        check(
            std::abs(
                decodeTorque(transport.sent.front()) + 0.6) <
                0.001,
            "joint torque must preserve virtual work through calibration");
    }
}

void testType2OperationFeedbackIsDecodedInJointCoordinates()
{
    FakeCanTransport transport;
    auto map = motorMap();
    map[0].position_sign = -1;
    map[0].joint_zero_at_motor_rad = 0.5;
    map[0].joint_to_motor_ratio = 2.0;

    raven_control::hal::MotorDriver driver(
        transport,
        map,
        limiters(true));
    transport.incoming.push_back(positionFeedback(1, 0.3F));
    transport.incoming.push_back(positionFeedback(2, 0.1F));
    transport.incoming.push_back(positionFeedback(3, -0.1F));
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "Type 17 position must bootstrap enable before Type 2 feedback");

    transport.incoming.push_back(operationFeedback(
        1,
        0.3,
        -1.25,
        2.5,
        35.6,
        0,
        2));
    driver.poll();

    const auto feedback = driver.feedback("joint_1");
    check(feedback && feedback->valid,
          "Type 2 feedback must provide a valid position");
    check(feedback && feedback->operation_feedback_valid,
          "Type 2 feedback must mark the full operation state valid");
    if (feedback) {
        check(
            feedback->source ==
                raven_control::hal::MotorFeedbackSource::Operation,
            "Type 2 feedback must record its source");
        check(std::abs(feedback->position_rad - 0.1) < 0.001,
              "Type 2 position must use joint calibration");
        check(std::abs(feedback->velocity_rad_s - 0.625) < 0.002,
              "Type 2 velocity must use joint calibration");
        check(std::abs(feedback->torque_nm + 5.0) < 0.003,
              "Type 2 torque must preserve virtual work");
        check(std::abs(feedback->temperature_celsius - 35.6) < 1e-9,
              "Type 2 temperature must decode tenths of a degree");
        check(feedback->fault_flags == 0,
              "healthy Type 2 feedback must have no fault flags");
        check(feedback->mode_state == 2,
              "Type 2 mode state must be decoded from the CAN ID");
    }

    transport.sent.clear();
    check(driver.requestMechanicalPositions(),
          "Type 17 request API must remain successful after enable");
    check(countFrames(transport, COMM_READ_PARAMETER) == 0,
          "enabled operation must rely on Type 2 instead of polling Type 17");
}

void testType2FaultLatchesAndStopsAll()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy Type 17 feedback must bootstrap the Type 2 fault test");
    transport.sent.clear();

    transport.incoming.push_back(operationFeedback(
        2,
        0.0,
        0.0,
        0.0,
        30.0,
        1));
    driver.poll();

    check(driver.faultLatched(),
          "nonzero Type 2 motor fault flags must latch a fault");
    check(!driver.isEnabled(),
          "Type 2 motor fault must disable the driver");
    check(countFrames(transport, COMM_STOP) == 3,
          "Type 2 motor fault must stop every configured motor");
}

void testType2HardLimitLatchesAndStopsAll()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy feedback must bootstrap the Type 2 limit test");
    transport.sent.clear();

    transport.incoming.push_back(operationFeedback(
        2,
        1.1,
        0.0,
        0.0,
        30.0));
    driver.poll();

    check(driver.faultLatched(),
          "Type 2 hard-limit position must latch a fault");
    check(!driver.isEnabled(),
          "Type 2 hard-limit fault must disable the driver");
    check(countFrames(transport, COMM_STOP) == 3,
          "Type 2 hard-limit fault must stop every configured motor");
    check(
        driver.faultReason().find("source=Type2") !=
            std::string::npos,
        "Type 2 hard-limit reason must identify its feedback source");
    check(
        driver.faultReason().find("limits=[-1.000000, 1.000000]") !=
            std::string::npos,
        "hard-limit reason must include the configured bounds");
    queueHealthyFeedback(transport);
    driver.poll();
    check(driver.faultLatched() && driver.enableAll() == MotorCommandResult::FaultLatched,
          "returning inside the limits must not clear the active hard-limit fault");
}

void testStopRequiresFreshType17BeforeReenable()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy Type 17 feedback must allow the initial enable");

    transport.incoming.push_back(operationFeedback(
        1,
        0.2,
        0.0,
        0.0,
        30.0));
    driver.poll();
    check(driver.stopAll(),
          "explicit stop must succeed before re-enable test");
    check(!driver.allFeedbackValid(),
          "stop must invalidate feedback from the previous mode");

    transport.incoming.push_back(operationFeedback(
        1,
        0.9,
        0.0,
        0.0,
        30.0));
    driver.poll();
    check(!driver.allFeedbackValid(),
          "delayed Type 2 feedback must be ignored while stopped");
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::InvalidFeedback,
        "re-enable must wait for fresh Type 17 feedback");

    queueHealthyFeedback(transport);
    driver.poll();
    check(driver.allFeedbackValid(),
          "fresh Type 17 feedback must restore bootstrap validity");
    for (const auto& motor : motorMap()) {
        const auto feedback = driver.feedback(motor.joint_name);
        check(
            feedback &&
                feedback->source == raven_control::hal::
                                        MotorFeedbackSource::
                                            MechanicalPosition,
            "stopped feedback must come from Type 17");
    }
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "fresh Type 17 feedback must allow re-enable");
}

void testEnabledDriverIgnoresDelayedType17()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy Type 17 feedback must allow enable");

    transport.incoming.push_back(operationFeedback(
        1,
        0.2,
        0.0,
        0.0,
        30.0));
    driver.poll();
    transport.incoming.push_back(positionFeedback(1, 1.1F));
    driver.poll();

    check(!driver.faultLatched(),
          "delayed Type 17 feedback must not fault an enabled driver");
    const auto feedback = driver.feedback("joint_1");
    check(
        feedback &&
            feedback->source ==
                raven_control::hal::MotorFeedbackSource::Operation,
        "enabled feedback source must remain Type 2");
    check(
        feedback && std::abs(feedback->position_rad - 0.2) < 0.001,
        "delayed Type 17 feedback must not overwrite Type 2 position");
}

void testBusVoltageCanBeReadWhileEnabled()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy feedback must allow enable before VBUS test");
    transport.incoming.push_back(operationFeedback(
        1,
        0.2,
        0.0,
        0.0,
        30.0));
    driver.poll();

    transport.sent.clear();
    check(driver.requestBusVoltages(),
          "VBUS Type 17 requests must be sent while enabled");
    check(countFrames(transport, COMM_READ_PARAMETER) == 3,
          "VBUS request must emit one Type 17 frame per motor");
    for (const auto& frame : transport.sent) {
        check(
            frame.data[0] ==
                    static_cast<std::uint8_t>(
                        PARAM_BUS_VOLTAGE & 0xFF) &&
                frame.data[1] ==
                    static_cast<std::uint8_t>(
                        PARAM_BUS_VOLTAGE >> 8),
            "VBUS request must address parameter 0x701C");
    }

    transport.incoming.push_back(busVoltageFeedback(1, 31.25F));
    driver.poll();
    const auto feedback = driver.feedback("joint_1");
    check(feedback && feedback->bus_voltage_valid,
          "VBUS response must set a separate validity flag");
    check(
        feedback &&
            std::abs(feedback->bus_voltage_v - 31.25) < 1e-6,
        "VBUS response must decode the float voltage");
    check(
        feedback &&
            feedback->source ==
                raven_control::hal::MotorFeedbackSource::
                    Operation,
        "VBUS response must not replace the position source");
}

void testStaleType2FeedbackAfterRunEntersPositionHold()
{
    DriverFixture fixture(20ms);
    fixture.enable();
    fixture.enterRun();
    auto& driver = fixture.driver;
    auto& transport = fixture.transport;

    check(
        driver.sendMitCommand(
            "joint_1", 0.2, 0.4, 8.0, 0.15, 0.3) ==
            raven_control::hal::MotorCommandResult::Sent,
        "joint 1 must cache a safe MIT command");
    check(
        driver.sendMitCommand(
            "joint_2", -0.2, -0.4, 9.0, 0.2, -0.3) ==
            raven_control::hal::MotorCommandResult::Sent,
        "joint 2 must cache a safe MIT command");
    check(
        driver.sendMitCommand(
            "joint_3", 0.1, 0.2, 10.0, 0.25, 0.1) ==
            raven_control::hal::MotorCommandResult::Sent,
        "joint 3 must cache a safe MIT command");
    transport.sent.clear();

    fixture.now += 30ms;
    check(driver.requestMechanicalPositions(),
          "enabled Type 17 request must remain a no-op success");
    check(
        driver.sendMitCommand(
            "joint_1", 0.8, 2.0, 20.0, 1.0, 1.0) ==
            raven_control::hal::MotorCommandResult::FeedbackHold,
        "stale Type 2 feedback after Run must enter position hold");
    check(driver.feedbackHoldLatched(),
          "feedback hold must remain latched");
    check(driver.isEnabled(),
          "feedback hold must keep the motors enabled");
    check(!driver.faultLatched(),
          "feedback hold alone must not latch a shutdown fault");
    check(countFrames(transport, COMM_STOP) == 0,
          "feedback hold must not send Type 4 stop frames");
    check(countFrames(transport, COMM_OPERATION_CONTROL) == 1,
          "feedback hold must continue sending Type 1 commands");
    check(
        std::abs(decodePosition(transport.sent.back()) - 0.2) < 0.001,
        "feedback hold must reuse the last safe position");
    check(
        std::abs(decodeVelocity(transport.sent.back())) < 0.002,
        "feedback hold must force desired velocity to zero");

    check(
        driver.sendMitCommand(
            "joint_2", 0.7, 3.0, 30.0, 2.0, 2.0) ==
            raven_control::hal::MotorCommandResult::FeedbackHold,
        "latched feedback hold must ignore later motion commands");
    check(
        std::abs(decodePosition(transport.sent.back()) + 0.2) < 0.001,
        "latched hold must preserve each joint's cached position");
    check(
        std::abs(decodeVelocity(transport.sent.back())) < 0.002,
        "every latched hold command must use zero velocity");

    check(driver.stopAll(),
          "explicit user stop must disable all motors from hold");
    check(!driver.isEnabled(),
          "explicit stop must leave the driver disabled");
    check(!driver.feedbackHoldLatched(),
          "explicit stop must clear feedback hold state");
    check(countFrames(transport, COMM_STOP) == 3,
          "explicit stop must send one Type 4 frame per motor");
}

void testClampedTargetStopsOutwardDesiredVelocity()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy joints must enable before velocity clamp test");
    transport.sent.clear();

    check(
        driver.sendMitCommand(
            "joint_1",
            2.0,
            3.0,
            8.0,
            0.15,
            0.0) ==
            raven_control::hal::MotorCommandResult::TargetClamped,
        "out-of-range target must report clamping");
    check(transport.sent.size() == 1,
          "velocity clamp test must emit one MIT frame");
    if (transport.sent.size() == 1) {
        check(
            std::abs(decodeVelocity(transport.sent.front())) < 0.002,
            "clamped target must send zero desired velocity");
    }
}

void testOutOfRangeVelocityLatchesAndStopsAll()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy joints must enable before velocity range test");
    transport.sent.clear();

    check(
        driver.sendMitCommand(
            "joint_1",
            0.0,
            raven_control::hal::RS02_OPERATION_MAX_VELOCITY_RAD_S +
                0.1,
            8.0,
            0.15,
            0.0) ==
            raven_control::hal::MotorCommandResult::InvalidCommand,
        "velocity outside the RS02 range must be rejected");
    check(driver.faultLatched(),
          "out-of-range velocity must latch a fault");
    check(countFrames(transport, COMM_STOP) == 3,
          "out-of-range velocity must stop every configured motor");
}

void testOutOfRangeGainLatchesAndStopsAll()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy joints must enable before gain range test");
    transport.sent.clear();

    check(
        driver.sendMitCommand(
            "joint_1",
            0.0,
            0.0,
            500.1,
            0.15,
            0.0) ==
            raven_control::hal::MotorCommandResult::InvalidCommand,
        "gain outside the RS02 range must be rejected");
    check(driver.faultLatched(),
          "out-of-range gain must latch a fault");
    check(countFrames(transport, COMM_STOP) == 3,
          "out-of-range gain must stop every configured motor");
}

void testA1FeedbackValidityUsesInjectedClock()
{
    DriverFixture fixture;
    const auto at_receive = fixture.now;
    fixture.now = at_receive - 1ms;
    check(!fixture.driver.allFeedbackValid(), "reject samples dated in the future");
    fixture.now = at_receive + 249ms;
    check(fixture.driver.allFeedbackValid(), "valid just before the freshness boundary");
    fixture.now = at_receive + 250ms;
    check(fixture.driver.allFeedbackValid(), "valid at the inclusive freshness boundary");
    fixture.now = at_receive + 251ms;
    check(!fixture.driver.allFeedbackValid(), "stale just after the freshness boundary");
    queueHealthyFeedback(fixture.transport);
    fixture.driver.poll();
    check(fixture.driver.allFeedbackValid(), "new samples use the advanced injected time");
}

void testL1OffHardLimitsReportWithoutFault()
{
    for (const auto& joint : motorMap()) {
        for (const float position_rad : {-1.1F, 1.1F}) {
            DriverFixture fixture;
            fixture.transport.incoming.push_back(
                positionFeedback(joint.motor_id, position_rad));
            fixture.driver.poll();

            const auto feedback = fixture.driver.feedback(joint.joint_name);
            check(feedback && feedback->valid && feedback->hard_limit_violation &&
                  feedback->source == MotorFeedbackSource::MechanicalPosition &&
                  std::abs(feedback->position_rad - position_rad) < 1e-9,
                  "OFF hard limit must report the measured angle and warning");
            check(!fixture.driver.faultLatched() && !fixture.driver.isEnabled() &&
                  fixture.transport.sent.empty(),
                  "OFF hard limit must neither fault nor send any frame");
        }
    }
}

void testL2OffHardLimitRejectsEnableUntilFreshReturn()
{
    DriverFixture fixture;
    // This more recent Type 17 is still queued when the operator requests enable.
    fixture.transport.incoming.push_back(positionFeedback(2, 1.1F));
    check(fixture.driver.enableAll() == MotorCommandResult::HardLimitViolation &&
          fixture.transport.sent.empty() && !fixture.driver.faultLatched(),
          "OFF hard limit must reject all enable frames without a fault");

    fixture.now += 1ms;
    fixture.transport.incoming.push_back(positionFeedback(2, 0.2F));
    fixture.driver.poll();
    const auto feedback = fixture.driver.feedback("joint_2");
    check(feedback && feedback->valid && !feedback->hard_limit_violation &&
          feedback->received_at == fixture.now &&
          std::abs(feedback->position_rad - 0.2) < 1e-6,
          "fresh in-range Type 17 must replace the out-of-range angle");
    check(fixture.transport.sent.empty() && !fixture.driver.isEnabled(),
          "in-range angle must not automatically re-enable");
    check(fixture.driver.enableAll() == MotorCommandResult::Sent &&
          countFrames(fixture.transport, COMM_ENABLE) == 3,
          "new explicit enable may proceed after the arm returns in range");
}

void testL3NonFiniteOffFeedbackInvalidatesPosition()
{
    const float inf = std::numeric_limits<float>::infinity();
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (const float position_rad : {nan, inf, -inf}) {
        DriverFixture fixture;
        fixture.transport.incoming.push_back(positionFeedback(2, position_rad));
        fixture.driver.poll();

        const auto feedback = fixture.driver.feedback("joint_2");
        check(feedback && !feedback->valid &&
              !std::isfinite(feedback->position_rad) &&
              feedback->source == MotorFeedbackSource::None &&
              feedback->received_at == MotorDriver::Clock::time_point{},
              "invalid Type 17 must invalidate the cached angle");
        check(fixture.driver.enableAll() == MotorCommandResult::InvalidFeedback &&
              fixture.transport.sent.empty() && !fixture.driver.faultLatched(),
              "invalid OFF angle must block enable with no stop or fault");
    }
}

void testR1ResetThenRunUsesOnlyRunPosition()
{
    DriverFixture fixture;
    fixture.enable();
    fixture.now += 10ms;
    for (const auto mode : {0, 1}) {
        fixture.transport.incoming.push_back(statusFeedback(1, mode, 0, 1.1));
        fixture.driver.poll();
        const auto feedback = fixture.driver.feedback("joint_1");
        check(feedback && feedback->valid && !feedback->operation_feedback_valid &&
              feedback->source == MotorFeedbackSource::MechanicalPosition &&
              feedback->position_rad == 0.0,
              "Reset/Calibration before Run must not be used as position");
        check(!fixture.driver.faultLatched() && !fixture.driver.allRunConfirmed(),
              "Reset/Calibration before Run must wait without fault");
    }
    fixture.transport.incoming.push_back(statusFeedback(1, 2, 0, 0.2));
    fixture.transport.incoming.push_back(statusFeedback(2, 2));
    fixture.driver.poll();
    const auto feedback = fixture.driver.feedback("joint_1");
    check(feedback && feedback->operation_feedback_valid &&
          feedback->source == MotorFeedbackSource::Operation &&
          std::abs(feedback->position_rad - 0.2) < 0.001 &&
          !fixture.driver.allRunConfirmed(),
          "each Run position may be used, all three are required for confirmation");
    fixture.transport.incoming.push_back(statusFeedback(3, 2));
    fixture.driver.poll();
    check(fixture.driver.allRunConfirmed() && !fixture.driver.faultLatched(),
          "three timely Run reports must confirm successful enable");
}

void testR2RunTimeoutOnSendAndPoll()
{
    for (const auto timeout : {20ms, 250ms}) {
        for (const bool poll_timeout : {false, true}) {
            DriverFixture fixture(timeout);
            fixture.enable();
            fixture.transport.incoming.push_back(statusFeedback(1, 2));
            fixture.transport.incoming.push_back(statusFeedback(2, 2));
            fixture.driver.poll();

            const auto deadline = std::min(timeout, 200ms);
            fixture.now += deadline - 1ms;
            fixture.driver.poll();
            check(fixture.driver.sendMitCommand("joint_1", 0, 0, 0, 0, 0) ==
                      MotorCommandResult::Sent,
                  "existing apps may send before all Run reports at startup");
            fixture.transport.sent.clear();
            fixture.now += 1ms;
            if (poll_timeout) {
                fixture.driver.poll();
            } else {
                check(fixture.driver.sendMitCommand("joint_3", 0, 0, 0, 0, 0) ==
                          MotorCommandResult::FaultLatched,
                      "send path must report a Run confirmation fault");
            }
            check(fixture.driver.faultLatched() && !fixture.driver.isEnabled() &&
                  !fixture.driver.allRunConfirmed() &&
                  fixture.driver.faultReason().find("Run confirmation timed out on joint_3") !=
                      std::string::npos &&
                  countFrames(fixture.transport, COMM_STOP) == 3 &&
                  countFrames(fixture.transport, COMM_OPERATION_CONTROL) == 0,
                  "deadline must stop all, including when Type 2 freshness is expiring");
        }
    }
}

void testR3LeavingRunFaultsEvenDuringHold()
{
    for (const auto& joint : motorMap()) {
        for (const auto mode : {0, 1}) {
            for (const bool during_hold : {false, true}) {
                DriverFixture fixture(20ms);
                fixture.enable();
                fixture.enterRun();
                if (during_hold) {
                    for (const auto& motor : motorMap()) {
                        check(fixture.driver.sendMitCommand(motor.joint_name, 0, 0, 0, 0, 0) ==
                                  MotorCommandResult::Sent, "snapshot for Hold");
                    }
                    fixture.now += 21ms;
                    check(fixture.driver.sendMitCommand("joint_1", 0, 0, 0, 0, 0) ==
                              MotorCommandResult::FeedbackHold, "fixture Hold");
                }

                fixture.transport.sent.clear();
                fixture.transport.incoming.push_back(statusFeedback(joint.motor_id, mode));
                fixture.driver.poll();
                check(fixture.driver.faultLatched() && !fixture.driver.isEnabled() &&
                      fixture.driver.faultReason().find("Motor left Run on " + joint.joint_name) !=
                          std::string::npos &&
                      countFrames(fixture.transport, COMM_STOP) == 3,
                      "one Reset/Calibration after Run must stop all axes");
            }
        }
    }
}

void testR4FaultBitsAndRunTimeoutTakePriority()
{
    for (std::uint8_t mode : {0, 1, 2}) {
        DriverFixture fixture;
        fixture.enable();
        fixture.transport.incoming.push_back(statusFeedback(2, mode, 1));
        fixture.driver.poll();
        check(fixture.driver.faultLatched() &&
              fixture.driver.faultReason().find("RS02 Type 2 fault flags") != std::string::npos &&
              countFrames(fixture.transport, COMM_STOP) == 3,
              "nonzero Type 2 motor fault bits must fault before Run regardless of mode");
    }

    DriverFixture fixture(20ms);
    fixture.enable();
    fixture.now += 20ms;
    fixture.transport.incoming.push_back(statusFeedback(2, 2));
    fixture.driver.poll();
    check(fixture.driver.faultLatched() &&
          fixture.driver.faultReason().find("Run confirmation timed out") != std::string::npos &&
          !fixture.driver.feedbackHoldLatched() &&
          countFrames(fixture.transport, COMM_STOP) == 3,
          "Run timeout takes priority over feedback expiry and a Run frame processed at deadline");
}

void testR5QueuedOldResponsesDoNotConfirmNewRun()
{
    DriverFixture fixture;
    fixture.enable();
    fixture.enterRun();
    check(fixture.driver.stopAll(), "fixture stop");
    queueHealthyFeedback(fixture.transport);
    fixture.driver.poll();
    fixture.transport.sent.clear();
    queueStatus(fixture.transport, 2);
    check(fixture.driver.enableAll() == MotorCommandResult::Sent, "fixture re-enable");
    fixture.driver.poll();
    check(!fixture.driver.allRunConfirmed(), "pre-enable queued Run frames must not confirm Run");
    for (const auto& joint : motorMap()) {
        const auto feedback = fixture.driver.feedback(joint.joint_name);
        check(feedback && feedback->source == MotorFeedbackSource::MechanicalPosition &&
              !feedback->operation_feedback_valid,
              "pre-enable queued Type 2 must not overwrite new bootstrap position");
    }
    fixture.transport.incoming.push_back(positionFeedback(1, 1.1F));
    fixture.transport.incoming.push_back(statusFeedback(1, 0, 0, 1.1));
    fixture.driver.poll();
    const auto bootstrap = fixture.driver.feedback("joint_1");
    check(bootstrap && bootstrap->source == MotorFeedbackSource::MechanicalPosition &&
          bootstrap->position_rad == 0.0 && !fixture.driver.faultLatched(),
          "late Type 17 and Reset after enable must not be used as active position");
    fixture.enterRun();
}

bool noInternalMotorClear(const FakeCanTransport& transport)
{
    return std::all_of(
        transport.sent.begin(), transport.sent.end(), [](const auto& frame) {
            return communicationType(frame) != COMM_STOP || frame.data[0] == 0;
        });
}

void testC1ResetNeedsExplicitConfirmationAndLeavesOff()
{
    DriverFixture fixture;
    fixture.latchFault();
    check(fixture.driver.confirmFaultReset() == FaultResetResult::NotStarted &&
          fixture.driver.faultLatched(), "confirm without begin cannot clear fault");
    check(fixture.driver.beginFaultReset() == FaultResetResult::Pending &&
          countFrames(fixture.transport, COMM_STOP) == 3 &&
          countFrames(fixture.transport, COMM_READ_PARAMETER) == 3,
          "begin separately sends stops and requests positions");
    check(fixture.driver.beginFaultReset() == FaultResetResult::Pending &&
          fixture.transport.sent.size() == 6,
          "repeated begin while pending must not restart reset or send more frames");
    fixture.queueResetAndPositions();
    fixture.driver.poll();
    check(fixture.driver.faultLatched() && fixture.driver.stopConfirmed() &&
          fixture.driver.enableAll() == MotorCommandResult::FaultLatched,
          "receiving all reset and position frames must not clear fault without confirmation");
    check(fixture.driver.confirmFaultReset() == FaultResetResult::Cleared &&
          !fixture.driver.faultLatched() && !fixture.driver.isEnabled() &&
          countFrames(fixture.transport, COMM_ENABLE) == 0 &&
          noInternalMotorClear(fixture.transport),
          "confirm clears only the driver latch and does not enable motors");

    fixture.now += 251ms;
    check(fixture.driver.enableAll() == MotorCommandResult::StaleFeedback &&
          countFrames(fixture.transport, COMM_ENABLE) == 0,
          "a separate later enable must recheck Type 17 freshness");
}

void testC2MissingOrStaleResponsesAndRunCannotClearFault()
{
    enum class Missing { Status, Position, StaleStatus, StalePosition, Run, Calibration };
    for (const auto missing : {Missing::Status, Missing::Position, Missing::StaleStatus,
                              Missing::StalePosition, Missing::Run, Missing::Calibration}) {
        DriverFixture fixture;
        fixture.latchFault();
        check(fixture.driver.beginFaultReset() == FaultResetResult::Pending, "begin reset");
        if (missing == Missing::StaleStatus)
            queueStatus(fixture.transport, 0);
        if (missing == Missing::StalePosition)
            queueHealthyFeedback(fixture.transport);
        fixture.driver.poll();
        fixture.now += 251ms;
        for (std::uint8_t id = 1; id <= 3; ++id) {
            if (missing != Missing::StaleStatus &&
                !(missing == Missing::Status && id == 3)) {
                const auto mode = missing == Missing::Run ? 2 :
                    missing == Missing::Calibration ? 1 : 0;
                fixture.transport.incoming.push_back(statusFeedback(id, mode));
            }
            if (missing != Missing::StalePosition &&
                !(missing == Missing::Position && id == 3)) {
                fixture.transport.incoming.push_back(positionFeedback(id, 0.0F));
            }
        }
        fixture.driver.poll();
        check(fixture.driver.confirmFaultReset() == FaultResetResult::Pending &&
              fixture.driver.faultLatched(),
              "missing, expired or non-Reset responses must not clear the fault");
        fixture.now += 749ms;
        fixture.driver.poll();
        check(fixture.driver.confirmFaultReset() == FaultResetResult::Failed &&
              fixture.driver.faultLatched() &&
              fixture.driver.enableAll() == MotorCommandResult::FaultLatched,
              "reset timeout must remain latched and block enable");
        fixture.queueResetAndPositions();
        fixture.driver.poll();
        check(fixture.driver.confirmFaultReset() == FaultResetResult::Failed &&
              countFrames(fixture.transport, COMM_ENABLE) == 0,
              "late valid reports cannot complete a failed reset");
        check(fixture.driver.beginFaultReset() == FaultResetResult::Pending,
              "only a new operator start can retry after timeout");
    }
}

void testC3ResetFailuresKeepFaultLatched()
{
    for (std::uint8_t id = 1; id <= 3; ++id) {
        DriverFixture fixture;
        fixture.latchFault();
        fixture.transport.fail_stop_motor = id;
        check(fixture.driver.beginFaultReset() == FaultResetResult::Failed &&
              fixture.driver.faultLatched() && !fixture.driver.stopConfirmed() &&
              countFrames(fixture.transport, COMM_STOP) == 3 &&
              countFrames(fixture.transport, COMM_READ_PARAMETER) == 0 &&
              noInternalMotorClear(fixture.transport),
              "stop write failure must attempt all stops, keep fault and fail reset");
    }
    for (const bool receive_error : {false, true}) {
        DriverFixture fixture;
        fixture.latchFault();
        check(fixture.driver.beginFaultReset() == FaultResetResult::Pending, "begin reset");
        fixture.transport.receive_error = receive_error;
        fixture.transport.incoming.push_back(statusFeedback(2, 0, 1));
        fixture.driver.poll();
        check(fixture.driver.confirmFaultReset() == FaultResetResult::Failed &&
              fixture.driver.faultLatched() && !fixture.driver.faultResetFailureReason().empty() &&
              fixture.driver.enableAll() == MotorCommandResult::FaultLatched &&
              countFrames(fixture.transport, COMM_ENABLE) == 0 &&
              noInternalMotorClear(fixture.transport),
              "motor fault bits or CAN receive error must fail reset without automatic enable");
    }
}

void testC4ResetRejectsOldQueueAndKeepsOffLimit()
{
    DriverFixture fixture;
    fixture.latchFault();
    fixture.queueResetAndPositions();
    fixture.driver.poll();
    // Linux transport returns an empty frame for a discarded standard frame.
    fixture.transport.incoming.emplace_back();
    fixture.queueResetAndPositions();
    check(fixture.driver.beginFaultReset() == FaultResetResult::Pending, "begin reset");
    fixture.driver.poll();
    check(!fixture.driver.stopConfirmed() && !fixture.driver.allFeedbackValid() &&
          fixture.driver.confirmFaultReset() == FaultResetResult::Pending,
          "both pre-reset cached and queued status/position must be discarded");

    fixture.queueResetAndPositions();
    fixture.transport.incoming.push_back(positionFeedback(2, 1.1F));
    fixture.driver.poll();
    check(fixture.driver.faultLatched(), "feedback cannot clear fault automatically");
    check(fixture.driver.confirmFaultReset() == FaultResetResult::Cleared &&
          fixture.driver.enableAll() == MotorCommandResult::HardLimitViolation &&
          !fixture.driver.faultLatched() && !fixture.driver.isEnabled() &&
          countFrames(fixture.transport, COMM_ENABLE) == 0,
          "out-of-range positions may clear driver fault but must block all enable frames");
}

void testC5StopConfirmationRequiresAllResetReports()
{
    DriverFixture fixture;
    fixture.enable();
    fixture.enterRun();
    queueStatus(fixture.transport, 0);
    check(fixture.driver.stopAll() && countFrames(fixture.transport, COMM_STOP) == 3,
          "stop should report all frames written");
    fixture.driver.poll();
    check(!fixture.driver.stopConfirmed(), "queued old Reset reports must not confirm stop");

    fixture.transport.incoming.push_back(statusFeedback(1, 0));
    fixture.transport.incoming.push_back(statusFeedback(2, 0));
    fixture.transport.incoming.push_back(statusFeedback(3, 2));
    fixture.driver.poll();
    check(!fixture.driver.stopConfirmed() && !fixture.driver.allFeedbackValid(),
          "partial Reset is unconfirmed and OFF Type 2 must not be a position sample");
    fixture.transport.incoming.push_back(statusFeedback(3, 0));
    fixture.driver.poll();
    const auto status = fixture.driver.motorStatus("joint_3");
    check(fixture.driver.stopConfirmed() && status && status->mode_state == 0 &&
          status->fault_flags == 0 && !fixture.driver.allFeedbackValid(),
          "only all three clean Reset reports confirm stop, with no Type 2 position");
}

void testInvalidTargetLatchesAndStopsAll()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy joints must enable before invalid-command test");
    transport.sent.clear();

    const auto result = driver.sendMitCommand(
        "joint_1",
        std::numeric_limits<double>::quiet_NaN(),
        0.0,
        40.0,
        5.0,
        0.0);

    check(
        result ==
            raven_control::hal::MotorCommandResult::InvalidCommand,
        "non-finite command must be rejected");
    check(driver.faultLatched(),
          "non-finite command must latch a fault");
    check(countFrames(transport, COMM_STOP) == 3,
          "non-finite command must stop every configured motor");
}

void testOutOfRangeTorqueLatchesAndStopsAll()
{
    FakeCanTransport transport;
    raven_control::hal::MotorDriver driver(
        transport,
        motorMap(),
        limiters(true));
    queueHealthyFeedback(transport);
    driver.poll();
    check(
        driver.enableAll() ==
            raven_control::hal::MotorCommandResult::Sent,
        "healthy joints must enable before torque range test");
    transport.sent.clear();

    check(
        driver.sendMitCommand(
            "joint_1",
            0.0,
            0.0,
            8.0,
            0.15,
            raven_control::hal::RS02_OPERATION_MAX_TORQUE_NM +
                0.1) ==
            raven_control::hal::MotorCommandResult::InvalidCommand,
        "feedforward torque outside the RS02 range must be rejected");
    check(driver.faultLatched(),
          "out-of-range torque must latch a fault");
    check(countFrames(transport, COMM_STOP) == 3,
          "out-of-range torque must stop every configured motor");
}

void testSupervisedDoesNotHideRuntimeFaultHandling()
{
    using namespace std::chrono_literals;
    using namespace raven_control::hal;
    FakeCanTransport transport;
    auto clock = MotorDriver::Clock::time_point{1s};
    MotorDriver driver(transport, motorMap(), limiters(true), HOST_ID, 250ms,
        [&] { return clock; }, MotorDriver::PowerFrameFormat::Rs02ZeroPadded,
        MotorDriver::ControlPolicy::Supervised);
    queueHealthyFeedback(transport);
    driver.poll();
    check(driver.requestRunModes(), "supervised OFF policy can read run_mode");
    check(driver.enableAll() == MotorCommandResult::Sent, "supervised fixture enables");

    const auto stops = countFrames(transport, COMM_STOP);
    const auto before_clamp = transport.sent.size();
    check(driver.sendMitCommand("joint_1", 0.95, 0, 40, 3, 0) == MotorCommandResult::TargetClamped &&
          transport.sent.size() == before_clamp, "supervised clamp is reported without issuing a frame");

    transport.mit_failure = CanSendResult::WouldBlock;
    check(driver.sendMitCommand("joint_1", 0, 0.1, 40, 3, 0) == MotorCommandResult::CanWriteWouldBlock,
          "supervisor receives transient failure");
    transport.mit_failure = CanSendResult::Rejected;
    check(driver.sendMitCommand("joint_1", 0, 0.1, 40, 3, 0) == MotorCommandResult::CanWriteRejected &&
          countFrames(transport, COMM_STOP) == stops && !driver.faultLatched(),
          "gate rejection remains distinct without an implicit stop");

    transport.mit_failure = CanSendResult::Error;
    check(driver.sendMitCommand("joint_1", 0, 0.1, 40, 3, 0) == MotorCommandResult::CanWriteFailure &&
          countFrames(transport, COMM_STOP) == stops + 3 && driver.faultLatched(),
          "permanent send failure still stops and latches");
}

}  // namespace

int main()
{
    testEnableRequiresConfirmedLimits();
    testTargetIsClampedBeforeCanWrite();
    testOfficialGainEncoding();
    testPositionCalibration();
    testType2OperationFeedbackIsDecodedInJointCoordinates();
    testType2FaultLatchesAndStopsAll();
    testType2HardLimitLatchesAndStopsAll();
    testStopRequiresFreshType17BeforeReenable();
    testEnabledDriverIgnoresDelayedType17();
    testBusVoltageCanBeReadWhileEnabled();
    testStaleType2FeedbackAfterRunEntersPositionHold();
    testClampedTargetStopsOutwardDesiredVelocity();
    testOutOfRangeVelocityLatchesAndStopsAll();
    testOutOfRangeGainLatchesAndStopsAll();
    testA1FeedbackValidityUsesInjectedClock();
    testL1OffHardLimitsReportWithoutFault();
    testL2OffHardLimitRejectsEnableUntilFreshReturn();
    testL3NonFiniteOffFeedbackInvalidatesPosition();
    testR1ResetThenRunUsesOnlyRunPosition();
    testR2RunTimeoutOnSendAndPoll();
    testR3LeavingRunFaultsEvenDuringHold();
    testR4FaultBitsAndRunTimeoutTakePriority();
    testR5QueuedOldResponsesDoNotConfirmNewRun();
    testC1ResetNeedsExplicitConfirmationAndLeavesOff();
    testC2MissingOrStaleResponsesAndRunCannotClearFault();
    testC3ResetFailuresKeepFaultLatched();
    testC4ResetRejectsOldQueueAndKeepsOffLimit();
    testC5StopConfirmationRequiresAllResetReports();
    testInvalidTargetLatchesAndStopsAll();
    testOutOfRangeTorqueLatchesAndStopsAll();
    testSupervisedDoesNotHideRuntimeFaultHandling();

    if (failures != 0) {
        std::cerr << failures << " motor driver safety test(s) failed\n";
        return 1;
    }
    std::cout << "All motor driver safety tests passed\n";
    return 0;
}
