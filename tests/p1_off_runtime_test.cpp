#include "raven_control/input/keyboard_input.hpp"
#include "raven_control/runtime/instance_lock.hpp"
#include "raven_control/runtime/motor_session.hpp"
#include "raven_control/runtime/status_view.hpp"

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <cstdlib>
#include <fcntl.h>
#include <filesystem>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>

namespace {

using namespace std::chrono_literals;
using namespace raven_control::runtime;
using raven_control::input::KeyParser;
using raven_control::input::OperatorEvent;
using raven_control::input::OperatorEvents;
using raven_control::hal::CanFrame;
using raven_control::hal::CanReceiveResult;
using raven_control::hal::FaultResetResult;

void require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

OperatorEvents key(OperatorEvent event)
{
    OperatorEvents events;
    events.commands.push_back(event);
    return events;
}

void testK1StopWinsEveryPosition()
{
    for (const auto* bytes : {" 1YCQ", "1Y CQ", "1YCQ "}) {
        KeyParser parser;
        const auto events = parser.parse(bytes, Clock::time_point{1s});
        require(events.stop && events.commands.empty(), "STOP priority");
    }
}

void testK2SplitEscapeSequences()
{
    const Clock::time_point start{1s};
    for (const std::string_view bytes : {"\x1b[D", "\x1bOQ", "\x1b[15;2~", "\x1b[[D"}) {
        for (std::size_t split = 0; split <= bytes.size(); ++split) {
            KeyParser parser;
            require(parser.parse(bytes.substr(0, split), start).commands.empty(), "escape prefix");
            require(parser.parse(bytes.substr(split), start + 20ms).commands.empty(), "escape suffix");
            require(parser.parse("q", start + 21ms).commands ==
                        std::vector<OperatorEvent>{OperatorEvent::Quit}, "post-sequence Q");
        }
    }
    KeyParser parser;
    (void)parser.parse("\x1b[", start);
    require(parser.parse("D Q", start + 20ms).stop, "STOP inside escape stream");
}

void testK3EscapeTimeouts()
{
    const Clock::time_point start{1s};
    for (const auto& args : {std::pair{"\x1b", 50ms}, std::pair{"\x1b[23", 100ms}}) {
        for (const auto delta : {-1ms, 0ms, 1ms}) {
            KeyParser parser;
            (void)parser.parse(args.first, start);
            const auto late = start + args.second + delta;
            // Q is a complete CSI final byte, or untrusted tail after expiry.
            require(parser.parse("Q", late).commands.empty(), "late escape suffix");
            (void)parser.parse("", late + 101ms);
            require(parser.parse("q", late + 102ms).commands ==
                        std::vector<OperatorEvent>{OperatorEvent::Quit}, "normal input after quiet");
        }
    }
}

void testK4CaseAndUtf8()
{
    const Clock::time_point start{1s};
    KeyParser upper;
    KeyParser lower;
    require(upper.parse("CYQ1", start).commands == lower.parse("cyq1", start).commands,
            "case folding");
    const std::string text = "한글";
    for (std::size_t split = 0; split <= text.size(); ++split) {
        KeyParser parser;
        const auto first = parser.parse(std::string_view(text).substr(0, split), start);
        const auto next = parser.parse(std::string_view(text).substr(split), start + 20ms);
        require(first.commands.empty() && next.commands.empty() &&
                first.english_keyboard_notice != next.english_keyboard_notice,
                "split Korean input produces a single hint");
        require(!parser.parse(text, start + 21ms).english_keyboard_notice, "no repeated hint");
    }
    for (const auto* invalid : {"\xffQY", "\xe3Q", "\xe0\x80\x80Q", "\xed\xa0\x80Y"}) {
        KeyParser parser;
        const auto events = parser.parse(invalid, start);
        require(events.commands.empty() && events.english_keyboard_notice, "malformed UTF-8");
    }
}

void testK5OverflowQuarantine()
{
    const Clock::time_point start{1s};
    KeyParser parser;
    const auto first = parser.parse("CCCCCCCCCCCCCCCQY", start);
    require(first.stop && first.commands.empty(), "overflow must STOP");
    const auto pasted = parser.parse("QYY", start + 20ms);
    require(!pasted.stop && pasted.commands.empty(), "continued paste ignored");
    const auto space = parser.parse("Y Q", start + 50ms);
    require(space.stop && space.commands.empty(), "STOP during quarantine");
    (void)parser.parse("", start + 149ms);
    require(parser.parse("Q", start + 149ms).commands.empty(), "quarantine until quiet");
    (void)parser.parse("", start + 249ms);
    require(parser.parse("1", start + 250ms).commands ==
                std::vector<OperatorEvent>{OperatorEvent::Off}, "recover after quiet");
}

void testK6RepeatedKeysAndInputEnd()
{
    const Clock::time_point start{1s};
    KeyParser parser;
    require(parser.parse("cY", start).commands.size() == 2, "first C/Y");
    for (int i = 1; i <= 9; ++i)
        require(parser.parse("CY", start + i * 80ms).commands.empty(), "autorepeat");
    require(parser.parse("Y", start + 3219ms).commands.empty(), "Y at 2499 ms is not fresh");
    require(parser.parse("y", start + 5719ms).commands ==
            std::vector<OperatorEvent>{OperatorEvent::Confirm}, "Y at 2500 ms is fresh");
    require(parser.parse("Y", start + 8220ms).commands.size() == 1, "Y above 2500 ms");
    const auto ended = parser.parse("", start + 8221ms, true);
    require(ended.input_ended, "EOF or read error is a termination event");

    const int master = ::posix_openpt(O_RDWR | O_NOCTTY);
    require(master >= 0 && ::grantpt(master) == 0 && ::unlockpt(master) == 0,
            "open a pseudoterminal for the read error test");
    const char* name = ::ptsname(master);
    require(name != nullptr, "find pseudoterminal slave");
    const int slave = ::open(name, O_RDWR | O_NOCTTY);
    require(slave >= 0, "open pseudoterminal slave");
    {
        raven_control::input::KeyboardInput keyboard(slave);
        require(::close(slave) == 0, "invalidate test descriptor");
        require(keyboard.poll(start).input_ended, "read error requests safe termination");
    }
    (void)::close(master);
}

std::uint8_t type(const CanFrame& frame)
{
    return (frame.id >> 24) & 0x1F;
}

std::uint16_t parameter(const CanFrame& frame)
{
    return frame.data[0] | (std::uint16_t(frame.data[1]) << 8);
}

class FakeTransport final : public raven_control::hal::CanTransport {
public:
    bool send(const CanFrame& frame) override
    {
        const auto id = frame.id & 0xFF;
        const bool stop = type(frame) == 4 && frame.dlc == 8 &&
            std::all_of(frame.data.begin(), frame.data.end(), [](auto byte) { return byte == 0; });
        const bool read = type(frame) == 17 && frame.dlc == 8 &&
            (parameter(frame) == 0x7019 || parameter(frame) == 0x701C) &&
            std::all_of(frame.data.begin() + 2, frame.data.end(),
                        [](auto byte) { return byte == 0; });
        require((stop || read) && id >= 1 && id <= 3, "forbidden P1 CAN frame");
        sent.push_back(frame);
        if (stop)
            stop_times[id - 1].push_back(*clock);
        return !(stop && id == fail_stop_id) && !(read && parameter(frame) == fail_parameter);
    }

    CanReceiveResult receive(CanFrame& frame, std::chrono::milliseconds) override
    {
        if (receive_error) {
            receive_error = false;
            return CanReceiveResult::Error;
        }
        if (incoming.empty())
            return CanReceiveResult::Timeout;
        frame = incoming.front();
        incoming.pop_front();
        return CanReceiveResult::Received;
    }

    void status(std::uint8_t id, std::uint8_t mode = 0, std::uint8_t faults = 0)
    {
        CanFrame frame;
        frame.id = (2U << 24) | (std::uint32_t(mode) << 22) |
            (std::uint32_t(faults) << 16) | (std::uint32_t(id) << 8) | 0xFD;
        frame.dlc = 8;
        incoming.push_back(frame);
    }

    void resetAll()
    {
        for (const auto id : {1, 2, 3})
            status(id);
    }

    void value(std::uint8_t id, std::uint16_t parameter_id, float v)
    {
        CanFrame frame;
        frame.id = (17U << 24) | (std::uint32_t(id) << 8) | 0xFD;
        frame.dlc = 8;
        frame.data[0] = parameter_id & 0xFF;
        frame.data[1] = parameter_id >> 8;
        std::memcpy(frame.data.data() + 4, &v, sizeof(v));
        incoming.push_back(frame);
    }

    std::size_t count(std::uint8_t wanted, std::uint16_t register_id = 0) const
    {
        return std::count_if(sent.begin(), sent.end(), [&](const auto& frame) {
            return type(frame) == wanted && (!register_id || parameter(frame) == register_id);
        });
    }

    const Clock::time_point* clock = nullptr;
    std::array<std::vector<Clock::time_point>, 3> stop_times;
    std::vector<CanFrame> sent;
    std::deque<CanFrame> incoming;
    std::uint8_t fail_stop_id = 0;
    std::uint16_t fail_parameter = 0;
    bool receive_error = false;
};

raven_control::config::MotorRuntimeConfig config()
{
    raven_control::config::MotorRuntimeConfig result;
    for (std::size_t i = 0; i < joint_names.size(); ++i) {
        raven_control::config::JointMotorRuntimeConfig joint;
        joint.joint_name = joint_names[i];
        joint.motor_id = i + 1;
        joint.position_control.max_slew_rate_rad_s = 1.0;
        result.joints.push_back(joint);
    }
    return result;
}

raven_control::safety::JointLimiter limiter(double minimum, double maximum, double margin = 0)
{
    raven_control::safety::JointLimitConfig config;
    config.joint_name = "test";
    config.confirmed = true;
    config.hard_min_rad = minimum;
    config.hard_max_rad = maximum;
    config.soft_margin_rad = margin;
    return raven_control::safety::JointLimiter(config);
}

raven_control::safety::JointLimiterMap limits()
{
    raven_control::safety::JointLimiterMap result;
    for (const auto* name : joint_names)
        result.emplace(name, limiter(-1, 1, 0.1));
    return result;
}

struct Fixture {
    Clock::time_point now{1s};
    FakeTransport* wire = nullptr;
    MotorSession motors{config(), limits(), [this] { return now; }};
    ModeManager mode;

    Fixture()
    {
        auto fake = std::make_unique<FakeTransport>();
        wire = fake.get();
        wire->clock = &now;
        motors.start(std::move(fake), now);
    }

    RobotState state() const { return motors.state(now); }

    void tick(Clock::duration elapsed = {}, const OperatorEvents& input = {}, bool signal = false)
    {
        now += elapsed;
        motors.poll();
        motors.applyOffRequests(mode.update(input, state(), now, signal), now);
    }

    void confirmStop()
    {
        wire->resetAll();
        tick();
        require(state().stop_confirmed, "confirm all axes in fixture");
    }

    void faultThenStop()
    {
        confirmStop();
        wire->receive_error = true;
        tick();
        require(state().fault_latched, "fixture fault");
        tick(100ms);
        confirmStop();
        tick(100ms);
    }

    void beginReset()
    {
        tick(1ms, key(OperatorEvent::ResetFault));
        require(mode.prompt().has_value(), "fault prompt requested");
        mode.armDisplayedPrompt(mode.prompt()->id, now);
        tick(1ms, key(OperatorEvent::Confirm));
        require(state().fault_reset == FaultResetResult::Pending, "operator reset started");
    }

    void allPositions(float angle = 0)
    {
        for (const auto id : {1, 2, 3})
            wire->value(id, 0x7019, angle);
    }
};

void testM1UnavailableAndAlreadyOff()
{
    Fixture f;
    f.confirmStop();
    f.wire->sent.clear();
    KeyParser parser;
    for (char c : std::string("234567wseDRFtvxzhb\r\n")) {
        f.tick(1ms, parser.parse(std::string_view(&c, 1), f.now));
        require(f.mode.notice() == "아직 사용할 수 없습니다.", "unavailable key notice");
    }
    f.tick(1ms, key(OperatorEvent::Off));
    require(f.mode.notice() == "이미 OFF입니다." && f.wire->sent.empty(), "no command frames");
}

void testM2OnlyNewPromptConfirmation()
{
    const Clock::time_point start{1s};
    RobotState state;
    state.fault_latched = true;
    state.fault_reason = "fault";
    for (const auto delta : {4999ms, 5000ms, 5001ms}) {
        ModeManager mode;
        require(!mode.update(key(OperatorEvent::Confirm), state, start).begin_fault_reset,
                "Y without prompt ignored");
        auto both = key(OperatorEvent::ResetFault);
        both.commands.push_back(OperatorEvent::Confirm);
        require(!mode.update(both, state, start).begin_fault_reset && mode.prompt(),
                "C/Y same batch cannot confirm");
        require(!mode.update(key(OperatorEvent::Confirm), state, start).begin_fault_reset,
                "Y before display ignored");
        mode.armDisplayedPrompt(mode.prompt()->id, start);
        require(mode.update(key(OperatorEvent::Confirm), state, start + delta).begin_fault_reset ==
                    (delta < 5000ms), "confirmation expiry endpoints");
    }
    for (bool stop : {false, true}) {
        ModeManager mode;
        (void)mode.update(key(OperatorEvent::ResetFault), state, start);
        mode.armDisplayedPrompt(mode.prompt()->id, start);
        auto changed = state;
        changed.fault_reason = "different failure";
        auto events = key(OperatorEvent::Confirm);
        events.stop = stop;
        const auto result = mode.update(events, stop ? state : changed, start + 1ms);
        require(!result.begin_fault_reset && !mode.prompt(), "STOP or state change cancels Y");
    }
}

void testS1StartupStopAndConfirmation()
{
    Fixture f;
    require(f.wire->sent.size() == 3 && f.wire->count(4) == 3, "first frames are only stops");
    std::array<unsigned, 4> counts{};
    for (const auto& frame : f.wire->sent)
        ++counts[frame.id & 0xFF];
    require(counts == std::array<unsigned, 4>{0, 1, 1, 1}, "one stop per joint");
    require(!f.state().stop_confirmed, "writing stop is not a Reset report");
    f.wire->status(1);
    f.wire->status(2);
    f.tick(10ms);
    require(!f.state().stop_confirmed, "two axes is insufficient");
    f.wire->status(3);
    f.tick(1ms);
    require(f.state().stop_confirmed && !f.state().stop_retry_active, "all axes confirmed");
}

void testS2BoundedRetriesWithLateReset()
{
    Fixture f;
    f.wire->fail_stop_id = 2;
    for (int attempt = 2; attempt <= 5; ++attempt) {
        f.wire->status(1);
        f.tick(99ms);
        const auto previous_count = 3U + 4U * (attempt - 2);
        require(f.wire->count(4) == previous_count, "no early scheduled retransmit");
        f.tick(1ms);
        require(f.wire->count(4) == previous_count + 4 && f.state().stop_write_error,
                "each scheduled batch reaches all axes and retries the failed write");
    }
    f.tick(100ms);
    require(!f.state().stop_retry_active && !f.state().stop_confirmed &&
                f.wire->count(4) == 19, "retry limit and warning");
    f.tick(1s);
    require(f.wire->count(4) == 19 &&
                formatStatus({f.now, f.state(), {}, {}, {}}).find(stop_unconfirmed_notice) !=
                    std::string::npos, "persistent warning without more sends");

    Fixture late;
    for (int i = 0; i < 5; ++i)
        late.tick(100ms);
    require(late.wire->count(4) == 15 && !late.state().stop_retry_active, "silent retry limit");
    late.confirmStop();
    require(late.wire->count(4) == 15, "late complete Reset updates view without retry");
}

void testR10ImmediateFaultStop()
{
    for (auto elapsed : {0ms, 1ms, 99ms}) {
        Fixture f;
        f.now += elapsed;
        f.wire->receive_error = true;
        f.motors.poll();
        for (const auto& axis : f.wire->stop_times)
            require(axis.size() == 2 && axis.back() == f.now, "fault STOP suppressed by time");
        f.motors.applyOffRequests({}, f.now);
        f.tick(99ms);
        require(f.wire->count(4) == 6, "scheduled retry cannot send at 99 ms");
        f.tick(1ms);
        require(f.wire->count(4) == 9, "scheduled retry sends at 100 ms");
    }
}

void testR10ImmediateExceptionStop()
{
    for (auto elapsed : {0ms, 1ms, 99ms}) {
        Fixture f;
        f.now += elapsed;
        f.motors.stopAfterException();
        for (const auto& axis : f.wire->stop_times)
            require(axis.size() == 2 && axis.back() == f.now, "exception STOP suppressed by time");
    }
}

void testR10StopWriteFailureRetry()
{
    for (std::uint8_t failed_id : {1, 2, 3}) {
        Fixture f;
        f.wire->fail_stop_id = failed_id;
        f.now += 1ms;
        f.motors.stopAfterException();
        for (std::uint8_t id : {1, 2, 3}) {
            const auto& axis = f.wire->stop_times[id - 1];
            require(axis.size() == (id == failed_id ? 3U : 2U) && axis.back() == f.now,
                    "failed axis retried immediately, other axes still attempted");
        }
    }
}

void requireStopSpacing(const Fixture& fixture)
{
    for (const auto& axis : fixture.wire->stop_times) {
        for (std::size_t i = 1; i < axis.size(); ++i)
            require(axis[i] - axis[i - 1] >= 100ms, "wire STOP spacing is at least 100 ms");
    }
}

void testS3NeverDiscardStop()
{
    Fixture confirmed;
    confirmed.confirmStop();
    KeyParser parser;
    const auto press = [&](Fixture& f, Clock::duration elapsed) {
        const auto input = parser.parse(" ", f.now + elapsed);
        require(input.stop, "every Space is a STOP, even a repeat");
        f.tick(elapsed, input);
    };

    press(confirmed, 1ms);
    require(confirmed.wire->count(4) == 3 && confirmed.state().stop_retry_active,
            "new STOP during wire cooldown must be queued");
    press(confirmed, 98ms);
    require(confirmed.wire->count(4) == 3, "no wire STOP at 99 ms");
    press(confirmed, 1ms);
    require(confirmed.wire->count(4) == 6, "queued STOP sent at 100 ms");
    confirmed.wire->resetAll();
    press(confirmed, 1ms);  // The confirmation and new Space arrive in one cycle.
    require(confirmed.wire->count(4) == 6 && confirmed.state().stop_retry_active,
            "Space at the confirmation boundary starts a new procedure");
    confirmed.tick(99ms);
    require(confirmed.wire->count(4) == 9, "queued Space survives confirmation");
    for (const auto interval : {100ms, 300ms, 600ms}) {
        confirmed.wire->resetAll();
        press(confirmed, interval);
    }
    require(confirmed.wire->count(4) == 18, "every Space after confirmation starts another batch");

    Fixture silent;
    for (int i = 0; i < 24; ++i)
        press(silent, 20ms);
    require(silent.wire->count(4) == 15 && silent.state().stop_retry_active,
            "held Space keeps the first bounded procedure before its final response window");
    press(silent, 20ms);
    require(silent.wire->count(4) == 18, "held Space restarts after five exhausted attempts");
    press(silent, 100ms);
    require(silent.wire->count(4) == 21, "new procedure proceeds at bounded wire cadence");
    requireStopSpacing(confirmed);
    requireStopSpacing(silent);
}

void testS4RejectNonResetAfterConfirmation()
{
    for (const auto mode_and_fault : {std::pair{2, 0}, std::pair{1, 0}, std::pair{0, 1}}) {
        Fixture f;
        f.confirmStop();
        f.wire->status(2, mode_and_fault.first, mode_and_fault.second);
        f.tick(1ms);
        require(!f.state().stop_confirmed && f.state().stop_retry_active,
                "new non-Reset/fault immediately invalidates stop");
    }
}

void testS5TelemetrySchedulesAndFailures()
{
    Fixture f;
    f.confirmStop();
    f.wire->sent.clear();
    f.tick(99ms);
    require(f.wire->sent.empty(), "no early angle/voltage request");
    f.wire->fail_parameter = 0x7019;
    f.tick(1ms);
    require(f.wire->count(17, 0x7019) == 3 && f.state().position_request_failed &&
            f.wire->count(17, 0x701C) == 0, "angle request failure recorded");
    f.wire->value(1, 0x701C, 36.0F);
    f.wire->fail_parameter = 0x701C;
    f.tick(3s);
    require(f.wire->count(17, 0x7019) == 6 && f.wire->count(17, 0x701C) == 3 &&
            !f.state().position_request_failed && f.state().voltage_request_failed &&
            f.state().joints[0].voltage_fresh, "only one request group each after a delay");
    auto text = formatStatus({f.now, f.state(), {}, {}, {}});
    require(text.find("35 V 초과") != std::string::npos, "overvoltage warning");
    f.tick(2001ms);
    require(!f.state().joints[0].voltage_fresh &&
            f.state().joints[0].voltage_age == 2001ms, "stale voltage age");

    for (unsigned frame = 0; frame < 300; ++frame)
        f.wire->incoming.emplace_back();
    f.tick(1ms);
    require(f.wire->incoming.size() == 44, "receive drain is bounded per cycle");
    f.tick(1ms);
    require(f.wire->incoming.empty(), "next cycle handles remaining frames");
}

void testS6AnglesLimitsAndZeroPose()
{
    Fixture f;
    f.confirmStop();
    f.allPositions();
    f.tick(1ms);
    require(f.state().zero_pose_range, "fresh zero angles");
    f.wire->value(1, 0x7019, 1.1F);
    f.wire->value(2, 0x7019, 0.95F);
    f.wire->value(3, 0x7019, std::numeric_limits<float>::quiet_NaN());
    f.tick(1ms);
    auto state = f.state();
    require(!state.fault_latched && !state.zero_pose_range &&
            state.joints[0].position_fresh && state.joints[0].hard_limit_violation &&
            state.joints[1].soft_limit_violation && !state.joints[1].hard_limit_violation &&
            !state.joints[2].position_rad, "OFF limit and invalid samples distinguished");
    f.tick(251ms);
    state = f.state();
    require(!state.joints[0].position_fresh && state.joints[0].position_age == 251ms,
            "stale sample is identified");
    const auto text = formatStatus({f.now, state, {}, {}, {}});
    require(text.find("63.03") == std::string::npos &&
            text.find("받침대 위") == std::string::npos, "no stale angle or physical assertion");

    RobotState boundaries;
    for (auto& joint : boundaries.joints) {
        joint.position_fresh = true;
        joint.position_rad = -3.0 * radians_per_degree;
    }
    require(inZeroPoseRange(boundaries), "negative zero pose endpoint inclusive");
    boundaries.joints[0].position_rad = 3.0 * radians_per_degree;
    require(inZeroPoseRange(boundaries), "positive zero pose endpoint inclusive");
    boundaries.joints[0].position_rad = 3.01 * radians_per_degree;
    require(!inZeroPoseRange(boundaries), "outside zero pose threshold");
}

void testC1ManualResetOnly()
{
    Fixture f;
    f.confirmStop();
    f.wire->sent.clear();
    f.tick(1ms, key(OperatorEvent::ResetFault));
    require(!f.mode.prompt() && f.wire->sent.empty(), "C without fault");
    f.faultThenStop();
    f.wire->sent.clear();
    f.tick(1ms, key(OperatorEvent::Confirm));
    f.tick(1ms, key(OperatorEvent::ResetFault));
    f.tick(1ms, key(OperatorEvent::ResetFault));
    require(f.mode.prompt() && f.wire->sent.empty(), "C alone does not start reset");
    f.mode.armDisplayedPrompt(f.mode.prompt()->id, f.now);
    f.tick(1ms, key(OperatorEvent::Confirm));
    const auto stop_count = f.wire->count(4);
    f.tick(1ms, key(OperatorEvent::Confirm));
    f.tick(1ms, key(OperatorEvent::ResetFault));
    require(stop_count == 3 && f.wire->count(4) == stop_count,
            "only one startup sequence for repeated C/Y");
}

void testC2ResetSuccessFailureAndTimeout()
{
    for (int outcome : {0, 1, 2}) {
        Fixture f;
        f.faultThenStop();
        f.beginReset();
        if (outcome == 0) {
            f.wire->resetAll();
            f.allPositions();
            f.tick(1ms);
            require(f.state().fault_reset == FaultResetResult::Cleared &&
                    !f.state().fault_latched && f.state().stop_confirmed, "successful OFF reset");
        } else {
            if (outcome == 1)
                f.wire->status(1, 0, 1);
            f.tick(outcome == 1 ? 1ms : 1s);
            require(f.state().fault_reset == FaultResetResult::Failed &&
                    f.state().fault_latched && !f.state().fault_reset_failure.empty(),
                    "reset failure remains latched and explained");
            const auto stop_count = f.wire->count(4);
            f.wire->resetAll();
            f.allPositions();
            f.tick(200ms);
            require(f.state().fault_reset == FaultResetResult::Failed &&
                    f.wire->count(4) == stop_count, "no automatic reset or retry");
        }
    }
}

void testC3StopAndExitInterruptReset()
{
    Fixture busy;
    busy.wire->receive_error = true;
    busy.tick(1ms);
    busy.tick(1ms, key(OperatorEvent::ResetFault));
    require(busy.state().stop_retry_active && !busy.mode.prompt(), "cannot reset during retries");

    for (bool exit : {false, true}) {
        Fixture f;
        f.faultThenStop();
        f.beginReset();
        const auto stop_count = f.wire->count(4);
        f.wire->resetAll();
        f.allPositions();
        auto events = key(exit ? OperatorEvent::Quit : OperatorEvent::Confirm);
        events.stop = !exit;
        f.tick(1ms, events);
        require(f.wire->count(4) == stop_count + 3 &&
                f.state().fault_reset == FaultResetResult::Failed && f.state().fault_latched,
                "STOP/exit cancels ready confirmation and immediately sends all axes");
        f.tick(99ms);
        require(f.wire->count(4) == stop_count + 3, "no scheduled retry before 100 ms");
    }
}

void testL1DeviceLockAndAbnormalExit()
{
    auto pattern = (std::filesystem::temp_directory_path() / "raven-p1-lock.XXXXXX").string();
    const char* folder = ::mkdtemp(pattern.data());
    require(folder != nullptr, "create isolated lock directory");
    struct TestLocks {
        std::filesystem::path directory;
        ~TestLocks()
        {
            std::error_code error;
            for (const auto* name : {"test0", "test1", "symlink"})
                std::filesystem::remove(directory / (std::string("raven_main.") + name + ".lock"), error);
            std::filesystem::remove(directory, error);
        }
    } test_locks{folder};
    {
        InstanceLock first("test0", folder);
        InstanceLock distinct("test1", folder);
        bool refused = false;
        try { InstanceLock second("test0", folder); } catch (const std::exception&) { refused = true; }
        require(refused, "same-device second lock rejected");
    }
    const pid_t child = ::fork();
    require(child >= 0, "fork for abnormal lock exit");
    if (child == 0) {
        try {
            InstanceLock lock("test0", folder);
            ::_exit(0);  // Skip destructor deliberately.
        } catch (...) {
            ::_exit(1);
        }
    }
    int status = 0;
    require(::waitpid(child, &status, 0) == child && WIFEXITED(status) &&
                WEXITSTATUS(status) == 0, "child acquired lock before abnormal shutdown");
    InstanceLock restarted("test0", folder);
    const auto link = std::string(folder) + "/raven_main.symlink.lock";
    require(::symlink("/dev/null", link.c_str()) == 0, "test symlink");
    bool refused = false;
    try { InstanceLock linked("symlink", folder); } catch (const std::exception&) { refused = true; }
    require(refused, "symlink must be rejected");
}

void testT1LoopClockSkipsMissedPeriods()
{
    const Clock::time_point start{1s};
    LoopClock clock(20ms, start);
    clock.advance(start + 20ms);
    clock.advance(start + 105ms);
    require(clock.next() == start + 120ms && clock.stats().missed_cycles == 3 &&
            clock.stats().max_lateness == 65ms, "loop must skip missed deadlines");
    clock.advance(start + 110ms);
    require(clock.next() == start + 120ms, "no early catch-up");
}

void testZ1ZeroPoseMargin()
{
    const auto deg = radians_per_degree;
    require(zeroPoseMarginOk(limiter(-3 * deg, 3 * deg)), "above limit");
    require(zeroPoseMarginOk(limiter(-2 * deg, 2 * deg)), "inclusive limit");
    require(!zeroPoseMarginOk(limiter(-1.99 * deg, 3 * deg)), "below limit");
    require(zeroPoseMarginRad(limiter(3 * deg, 4 * deg)) < 0 &&
            !zeroPoseMarginOk(limiter(3 * deg, 4 * deg)), "zero outside soft limits");
}

void testX2BlockedScreenDoesNotDelayStop()
{
    struct Gate {
        std::mutex mutex;
        std::condition_variable changed;
        bool entered = false;
        bool release = false;
        bool returned = false;
    };
    auto gate = std::make_shared<Gate>();
    StatusView view([gate](std::string_view) {
        std::unique_lock lock(gate->mutex);
        gate->entered = true;
        gate->changed.notify_one();
        gate->changed.wait(lock, [&] { return gate->release; });
        gate->returned = true;
        gate->changed.notify_one();
        return false;
    });
    Fixture f;
    f.confirmStop();
    {
        const auto deadline = Clock::now() + 2s;
        std::unique_lock lock(gate->mutex);
        while (!gate->entered && Clock::now() < deadline) {
            lock.unlock();
            view.publish({f.now, f.state(), {}, {}, {}});
            lock.lock();
            gate->changed.wait_for(lock, 1ms, [&] { return gate->entered; });
        }
        require(gate->entered, "screen sink blocks in background thread");
    }
    f.tick(100ms, key(OperatorEvent::Quit));
    require(f.motors.nextStopWakeup() == f.now + 100ms,
            "retry wakeup caps an otherwise slower control loop");
    const auto started = Clock::now();
    for (int i = 0; i < 5; ++i)
        f.tick(100ms);
    const bool stopped_in_budget = view.stopUntil(started + 100ms);
    const auto duration = Clock::now() - started;
    {
        std::unique_lock lock(gate->mutex);
        gate->release = true;
        gate->changed.notify_one();
        require(gate->changed.wait_for(lock, 2s, [&] { return gate->returned; }),
                "test sink released");
    }
    require(!stopped_in_budget && duration < 250ms && f.wire->count(4) == 18 &&
            f.motors.readyToExit(f.now) && !f.state().stop_confirmed,
            "500 ms simulated deadline and no dependency on blocked screen");
}

void testR7ScreenSettlesBeforeFinalNotice()
{
    struct Output {
        std::mutex mutex;
        std::condition_variable changed;
        bool entered = false;
        std::vector<std::string> writes;
    };
    auto output = std::make_shared<Output>();
    StatusView view([output](std::string_view) {
        {
            std::lock_guard lock(output->mutex);
            output->entered = true;
        }
        output->changed.notify_one();
        std::this_thread::sleep_for(25ms);  // An in-flight stale redraw.
        output->writes.push_back("stale redraw");
        return true;
    });
    {
        const auto deadline = Clock::now() + 2s;
        std::unique_lock lock(output->mutex);
        // The production publisher can drop a frame while the writer starts.
        // Supply frames the way the main loop does until the sink has one.
        while (!output->entered && Clock::now() < deadline) {
            lock.unlock();
            view.publish({});
            lock.lock();
            output->changed.wait_for(lock, 1ms, [&] { return output->entered; });
        }
        require(output->entered, "in-flight screen write");
    }
    require(view.stopUntil(Clock::now() + 100ms), "screen settles within the output budget");
    output->writes.push_back(stop_unconfirmed_notice);
    require(output->writes == std::vector<std::string>{"stale redraw", stop_unconfirmed_notice},
            "the last safety notice follows every redraw");
}

}  // namespace

int main()
{
    const std::pair<const char*, void (*)()> tests[] = {
        {"K1", testK1StopWinsEveryPosition}, {"K2", testK2SplitEscapeSequences},
        {"K3", testK3EscapeTimeouts}, {"K4", testK4CaseAndUtf8},
        {"K5", testK5OverflowQuarantine}, {"K6", testK6RepeatedKeysAndInputEnd},
        {"M1", testM1UnavailableAndAlreadyOff}, {"M2", testM2OnlyNewPromptConfirmation},
        {"S1", testS1StartupStopAndConfirmation}, {"S2", testS2BoundedRetriesWithLateReset},
        {"S3", testS3NeverDiscardStop}, {"S4", testS4RejectNonResetAfterConfirmation},
        {"S5", testS5TelemetrySchedulesAndFailures}, {"S6", testS6AnglesLimitsAndZeroPose},
        {"C1", testC1ManualResetOnly}, {"C2", testC2ResetSuccessFailureAndTimeout},
        {"C3", testC3StopAndExitInterruptReset}, {"L1", testL1DeviceLockAndAbnormalExit},
        {"T1", testT1LoopClockSkipsMissedPeriods}, {"Z1", testZ1ZeroPoseMargin},
        {"X2", testX2BlockedScreenDoesNotDelayStop},
        {"R-7", testR7ScreenSettlesBeforeFinalNotice},
        {"P2-R10-fault", testR10ImmediateFaultStop},
        {"P2-R10-exception", testR10ImmediateExceptionStop},
        {"P2-R10-failed-axis", testR10StopWriteFailureRetry},
    };
    int failed = 0;
    for (const auto& [id, test] : tests) {
        try {
            test();
            std::cout << id << " PASS\n";
        } catch (const std::exception& error) {
            std::cerr << id << " FAIL: " << error.what() << '\n';
            ++failed;
        }
    }
    return failed ? 1 : 0;
}
