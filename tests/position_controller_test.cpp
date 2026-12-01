#include "raven_control/control/position_controller.hpp"
#include "raven_control/control/position_ramp.hpp"
#include "raven_control/control/joint_trajectory.hpp"
#include "raven_control/control/position_wire.hpp"
#include "raven_control/hal/mit_torque_codec.hpp"
#include "raven_control/runtime/robot_state.hpp"

#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {

using namespace raven_control;
using namespace raven_control::control;
using runtime::radians_per_degree;

void check(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

void testLimits()
{
    config::MotorRuntimeConfig motors;
    motors.gravity_compensation.enabled = true;
    motors.gravity_compensation.dry_run = false;
    motors.gravity_compensation.scale = 1.0;
    motors.gravity_compensation.max_joint_torque_nm = {0.2, 2.2, 0.2};
    safety::JointLimiterMap limits;
    const dynamics::JointVector kp{40, 60, 30}, kd{3.0, 3.0, 2.5};
    for (std::size_t i = 0; i < runtime::joint_names.size(); ++i) {
        config::JointMotorRuntimeConfig motor;
        motor.joint_name = runtime::joint_names[i];
        motor.motor_id = static_cast<std::uint8_t>(i + 1);
        motor.position_control = {kp[i], kd[i], 0.5};
        motors.joints.push_back(motor);

        safety::JointLimitConfig joint;
        joint.joint_name = motor.joint_name;
        joint.hard_min_rad = -1;
        joint.hard_max_rad = 1;
        joint.soft_margin_rad = 0.1;
        joint.confirmed = true;
        limits.emplace(joint.joint_name, safety::JointLimiter(joint));
    }
    const dynamics::JointVector gravity{0.01, 1.8, 0.12};
    const auto validated = validatePositionLimits(motors, limits, gravity);
    check(validated.valid() && validated.axes[1].max_speed_rad_s == 0.35,
          "approved fixture honors maximum commanded speed");
    for (double ratio : {0.5, 2.0}) {
        motors.joints[1].joint_to_motor_ratio = ratio;
        check(!validatePositionLimits(motors, limits, gravity).valid(), "nonunit ratio must lock");
    }
    motors.joints[1].joint_to_motor_ratio = 1.0;
    motors.joints[1].position_control = {8, 0.15, 0.4};
    check(!validatePositionLimits(motors, limits, gravity).valid(), "unapproved gains must lock");
}

void testTorque()
{
    const PositionAxisLimits j1{-0.9, 0.9, 0.35, 60, 3.5, 2.2, 5.5};
    for (double sign : {-1.0, 1.0}) {
        const PositionCommand command{sign * 2.4 * radians_per_degree, sign * 0.35,
                                      60, 3.5, sign * 1.87};
        check(!positionDriveTorqueAllowed(j1, command, 0.0), "velocity term takes example beyond 5.5 Nm");
        const auto adjusted = constrainPositionCommand(j1, command, 0.0, 0.0);
        check(adjusted && adjusted->speed_limited && !adjusted->target_limited &&
              adjusted->command.q_rad == command.q_rad &&
              adjusted->command.speed_rad_s * sign > 0.31 &&
              adjusted->command.speed_rad_s * sign < 0.32 &&
              positionDriveTorqueAllowed(j1, adjusted->command, 0.0),
              "same-pose command limited in both directions");
        const auto stale = constrainPositionCommand(j1, command, std::nullopt, sign * 0.2);
        check(stale && stale->command.speed_rad_s * sign > 0.198 &&
              stale->command.speed_rad_s * sign <= 0.2, "stale feedback forbids increasing decoded speed");
        const auto reverse = constrainPositionCommand(j1, command, std::nullopt, -sign * 0.2);
        check(reverse && reverse->command.speed_rad_s == 0, "stale feedback forbids reversal");
    }

    PositionCommand capped{0.08, 0, 60, 3.5, 2.2};
    const auto result = constrainPositionCommand(j1, capped, 0.0, 0.0);
    check(result && result->target_limited &&
          std::abs(result->command.q_rad) < 3 * radians_per_degree &&
          positionDriveTorqueAllowed(j1, result->command, 0.0), "error cap is applied before torque check");
    check(!constrainPositionCommand(j1, capped, 1.0, 0.0), "impossible soft-limit/error-cap intersection");
    capped.q_rad = std::numeric_limits<double>::quiet_NaN();
    check(!constrainPositionCommand(j1, capped, 0.0, 0.0), "nonfinite command rejected");
}

void testWire()
{
    const PositionAxisLimits j1{-0.9, 0.9, 0.35, 60, 3.5, 2.2, 5.5};
    const PositionCommand command{-2.4 * radians_per_degree, -0.35, 60, 3.5, -1.87};
    for (int sign : {-1, 1}) {
        const PositionWireAxis axis{2, sign, 0.18};
        const auto pack = [&](PositionCommand value) {
            hal::CanFrame frame{(1U << 24) |
                (std::uint32_t{hal::encodeRs02Torque(sign * value.feedforward_nm)} << 8) |
                axis.motor_id, 8, {}};
            const auto encode = [&](unsigned i, double code) {
                const auto word = static_cast<std::uint16_t>(code);
                frame.data[i] = static_cast<std::uint8_t>(word >> 8);
                frame.data[i + 1] = static_cast<std::uint8_t>(word);
            };
            encode(0, ((axis.motor_zero_rad + sign * value.q_rad) /
                         (720.0 * radians_per_degree) + 1.0) * 32767.5);
            encode(2, (sign * value.speed_rad_s / 44.0 + 1.0) * 32767.5);
            encode(4, (value.kp_nm_rad / 500.0) * 65535.0);
            encode(6, (value.kd_nm_s_rad / 5.0) * 65535.0);
            return frame;
        };
        const auto over = pack(command);
        check(!validatePositionFrame(over, axis, j1, {command, 0.0, {}, false}),
              "wire check rejects a velocity-inclusive over-limit command");
        const auto adjusted = constrainPositionCommand(j1, command, 0.0, 0.0);
        check(adjusted.has_value(), "a limited command exists");
        auto frame = pack(adjusted->command);
        const PositionWirePermit permit{adjusted->command, 0.0, {}, false};
        const auto accepted = validatePositionFrame(frame, axis, j1, permit);
        check(accepted && positionDriveTorqueAllowed(j1, *accepted, 0),
              "decoded limited command stays in bounds at both motor signs");
        auto invalid_permit=permit;
        invalid_permit.expected.feedforward_nm=j1.gravity_limit_nm+34.0/65535;
        check(!validatePositionFrame(pack(invalid_permit.expected),axis,j1,invalid_permit),"invalid authorization torque rejected independently of frame tolerance");
        invalid_permit=permit;invalid_permit.stationary=true;invalid_permit.expected.speed_rad_s=44.0/65535;
        check(!validatePositionFrame(pack(invalid_permit.expected),axis,j1,invalid_permit),"invalid stationary authorization rejected even at half a speed unit");
        frame.id ^= 1U;
        check(!validatePositionFrame(frame, axis, j1, permit), "wrong motor rejected");
        frame.id ^= 1U;
        frame.dlc = 7;
        check(!validatePositionFrame(frame, axis, j1, permit), "wrong DLC rejected");
        frame.dlc = 8;
        check(!validatePositionFrame(frame, axis, j1, {adjusted->command, {}, {}, false}),
              "stale feedback cannot authorize a first frame");
        check(!validatePositionFrame(frame, axis, j1, {adjusted->command, 0.0, {}, true}),
              "HOLD must not contain a nonzero speed");
        auto far_previous = *accepted;
        far_previous.q_rad -= 0.02;
        check(validatePositionFrame(frame, axis, j1,
                {adjusted->command, 0.0, far_previous, false}).has_value(),
              "larger correction toward fresh measured position allowed");
        far_previous.q_rad += 0.04;
        check(!validatePositionFrame(frame, axis, j1,
                {adjusted->command, 0.0, far_previous, false}),
              "larger correction away from measured position rejected");
        const PositionAxisLimits j2{-0.9, 0.9, 0.35, 30, 2.5, 0.2, 3.5};
        PositionCommand aligning{0, 0, 0, 3.0, 0};
        const auto aligning_frame = pack(aligning);
        PositionWirePermit entry{aligning, 0.0, {}, true, PositionRampPhase::StartDamping, 3.0};
        const auto prepared_entry = preparePositionFrame(j2, entry);
        check(prepared_entry && validatePositionFrame(pack(prepared_entry->permit.expected),
                                                       axis, j2, prepared_entry->permit),
              "allow J2 to start from its actual FLOAT Kd of 3.0");
        entry.phase = PositionRampPhase::Hold;
        check(!preparePositionFrame(j2, entry) && !validatePositionFrame(aligning_frame, axis, j2, entry),
              "HOLD requires J2 configured Kd of 2.5");
        entry.phase = PositionRampPhase::StartDamping;
        entry.phase_start_kd = 2.5;
        check(!validatePositionFrame(aligning_frame, axis, j2, entry),
              "another axis's FLOAT Kd cannot authorize this axis");
        entry.phase_start_kd = 3.0;
        aligning.kp_nm_rad = 1.0;
        entry.expected = aligning;
        check(!validatePositionFrame(pack(aligning), axis, j2, entry),
              "Kp is zero during damping alignment");
        aligning.kp_nm_rad = 0;
        aligning.kd_nm_s_rad = 3.002;
        entry.expected = aligning;
        check(!validatePositionFrame(pack(aligning), axis, j2, entry),
              "alignment rejects more than one encoding step outside its range");
    }
}

void testTrajectoryBraking()
{
    using dynamics::JointVector;
    const JointVector limits{0.35, 0.35, 0.35};
    for (double displacement_rad : {0.02, 0.35, 1.57}) {
        const JointTrajectory path({}, {displacement_rad, 0, 0}, limits);
        for (double at_s = 0; at_s < path.durationS(); at_s += 0.02) {
            TrajectoryCursor cursor(path);
            for (unsigned step = 0; step < static_cast<unsigned>(std::lround(at_s/0.02)); ++step)
                cursor.commit(cursor.preview(0.02));
            const auto start = cursor.preview(0.0);
            cursor.stop();
            const auto not_sent = cursor.preview(0.02);
            check(cursor.preview(0.02).elapsed_s == not_sent.elapsed_s,
                  "failed send does not advance the path");
            auto before = start;
            bool finished = false;
            for (unsigned step = 1; step <= 20; ++step) {
                cursor.stop(); // repeated STOP must not restart the brake timer
                const auto tick = cursor.preview(0.02);
                const auto pos = tick.target.positions_rad[0];
                check(pos >= before.target.positions_rad[0] && pos <= displacement_rad,
                      "STOP stays on certified segment");
                check(pos - start.target.positions_rad[0] <= 3.52 * radians_per_degree,
                      "STOP displacement is bounded");
                check(std::abs(tick.target.velocities_rad_s[0] - before.target.velocities_rad_s[0])
                        <= 2.0 * 0.02 + 1e-12, "STOP acceleration is bounded");
                cursor.commit(tick);
                before = tick;
                if (tick.finished) {
                    check(tick.target.velocities_rad_s[0] == 0,
                          "completed brake holds zero target speed");
                    finished = true;
                    break;
                }
            }
            check(finished, "STOP completes in 0.40 seconds");
        }
    }
}

void testSupportRamp()
{
    using Phase = PositionRampPhase;
    for (unsigned outcome = 0; outcome < 4; ++outcome) {
        PositionRamp ramp;
        ramp.start(false);
        for (unsigned tick = 0; tick < 130 && ramp.phase() != Phase::Hold; ++tick) {
            const auto next = ramp.preview(0.02);
            if (ramp.phase() == Phase::StartDamping)
                check(next.values.stiffness == 0 && next.values.gravity == 0,
                      "startup damping precedes other terms");
            if (ramp.phase() == Phase::StartStiffness)
                check(next.values.damping == 1 && next.values.gravity == 0,
                      "startup stiffness precedes gravity");
            ramp.commit(next);
        }
        check(ramp.phase() == Phase::Hold && ramp.accepted().gravity == 1,
              "all three startup ramps complete");
        SupportFeedback sample;
        sample.fresh = true;
        check(ramp.requestOff(sample), "home support check may start");
        for (unsigned tick = 0; tick < 240 && ramp.phase() != Phase::StopReady; ++tick) {
            if (outcome != 3)
                sample.sequence.fill(tick + 1);
            if (outcome == 1 && ramp.accepted().gravity < 0.7)
                sample.q_rad[1] = 0.51*radians_per_degree;
            if (outcome == 2)
                sample.torque_nm[1] = 0.51;
            ramp.observeSupport(sample);
            const auto next = ramp.preview(0.02);
            if (outcome != 0 && ramp.phase() == Phase::Restore) {
                check(ramp.preview(0.02).values.gravity == next.values.gravity,
                      "unsent support restore does not progress");
                for (unsigned k = 0; k < 12 && ramp.phase() == Phase::Restore; ++k)
                    ramp.commit(ramp.preview(0.02));
                break;
            }
            ramp.commit(next);
        }
        if (outcome == 0)
            check(ramp.phase() == Phase::StopReady, "fresh support permits the stop sequence");
        else
            check(ramp.phase() == Phase::Hold && ramp.accepted().gravity == 1,
                  "movement, support torque or duplicate feedback restore instead of stopping");
    }
}

void testFloatEntryDamping()
{
    using Phase = PositionRampPhase;
    const dynamics::JointVector kp{40, 60, 30}, kd{3.5, 3.5, 2.5};
    PositionRamp ramp;
    ramp.start(true);
    check(!ramp.wireGains(ramp.preview(0.02), kp, kd), "no ramp without per-axis wire anchors");
    ramp.captureWireAnchor({{}, {3.0, 2.0, 3.0}, {1, 1, 1}});
    const auto preview = ramp.preview(0.02);
    const auto first = ramp.wireGains(preview, kp, kd).value();
    check(first.kp_nm_rad == dynamics::JointVector{} &&
          first.kd_nm_s_rad[0] > 3 && first.kd_nm_s_rad[1] > 2 &&
          first.kd_nm_s_rad[2] < 3 && first.kd_nm_s_rad[2] > 2.5,
          "Kd approaches the configured value independently for each axis");
    ramp.captureWireAnchor(first);
    check(ramp.wireGains(ramp.preview(0.02), kp, kd)->kd_nm_s_rad == first.kd_nm_s_rad &&
          ramp.phase() == Phase::StartDamping, "partial send does not recapture the phase or advance it");

    auto sent = first;
    while (ramp.phase() == Phase::StartDamping) {
        const auto tick = ramp.preview(0.02);
        sent = ramp.wireGains(tick, kp, kd).value();
        ramp.commit(tick);
    }
    check(sent.kd_nm_s_rad == kd && sent.kp_nm_rad == dynamics::JointVector{},
          "all axes reach configured Kd before Kp begins");
    ramp.captureWireAnchor(sent);
    const auto stiffness_tick = ramp.preview(0.02);
    sent = ramp.wireGains(stiffness_tick, kp, kd).value();
    ramp.commit(stiffness_tick);
    ramp.abortFloatEntry();
    ramp.captureWireAnchor(sent);
    const auto abort = ramp.wireGains(ramp.preview(0.02), kp, kd).value();
    check(abort.kp_nm_rad[0] < sent.kp_nm_rad[0] &&
          abort.kd_nm_s_rad[0] < 3.5 && abort.kd_nm_s_rad[2] > 2.5 &&
          abort.gravity_scale == dynamics::JointVector{1, 1, 1},
          "abort reduces Kp, approaches Kd 3 in either direction and maintains gravity");
    const auto bounds = positionDampingBounds(Phase::FloatDamping, 2.5, 2.5, 2.96);
    check(bounds.minimum == 0 && bounds.maximum == 2.96, "wall damping takes priority");
}

void testDeviation()
{
    PositionDeviation limited;
    check(!limited.observe(1, 0.01, true), "one clip is not a tracking trip");
    check(!limited.observe(1, 0.01, true), "duplicate feedback is not counted");
    check(!limited.observe(2, 0.01, true), "two clips are not a tracking trip");
    check(!limited.observe(3, 0.01, false), "fresh unclipped sample clears streak");
    check(!limited.observe(4, 0.01, true) && !limited.observe(5, 0.01, true) &&
          limited.observe(6, 0.01, true), "three consecutive fresh clips trip");
    PositionDeviation tracking;
    check(tracking.observe(1, 3.01 * radians_per_degree, false), "error cap trips immediately");
    PositionDeviation sustained;
    const auto error = 2.6 * radians_per_degree;
    check(!sustained.observe(1, error, false) && !sustained.observe(2, error, false) &&
          sustained.observe(3, error, false), "three fresh tracking errors trip");
}

}  // namespace

int main()
{
    try {
        testLimits();
        testTorque();
        testDeviation();
        testTrajectoryBraking();
        testSupportRamp();
        testWire();
        testFloatEntryDamping();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
