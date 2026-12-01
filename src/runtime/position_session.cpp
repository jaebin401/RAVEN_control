#include "raven_control/runtime/motor_session.hpp"

#include <algorithm>
#include <cmath>
#include <exception>

namespace raven_control::runtime {

MotorSession::PositionSend MotorSession::sendPositionBatch(
    const std::array<control::PositionWirePermit, 3>& requested,
    const dynamics::JointVector& alpha, Clock::time_point now)
{
    using namespace std::chrono_literals;
    using hal::MotorCommandResult;
    const auto reject = [&] {
        skip_telemetry_ = true;
        return floated_ ? PositionSend::Descend : PositionSend::Stop;
    };

    sent_ = {};
    for(std::size_t i=0;i<3;++i)position_requested_[i]=requested[i].expected;
    if (!position_setup_ || !driver_.isEnabled() || !driver_.allRunConfirmed())
        return reject();

    std::array<control::PositionWirePermit, 3> authorized;
    for (std::size_t i = 0; i < authorized.size(); ++i) {
        if (!(alpha[i] >= 0 && alpha[i] <= 1))
            return reject();
        const auto command = control::preparePositionFrame(position_setup_->limits.axes[i], requested[i]);
        if (!command)
            return reject();
        authorized[i] = command->permit;
    }

    transport_.permitPosition(authorized, position_setup_->limits);
    for (std::size_t i = 0; i < authorized.size(); ++i) {
        const auto& command = authorized[i].expected;
        const auto result = driver_.sendMitCommand(joint_names[i], command.q_rad,
            command.speed_rad_s, command.kp_nm_rad, command.kd_nm_s_rad, command.feedforward_nm);
        if (result != MotorCommandResult::Sent) {
            skip_telemetry_ = true;
            if (result == MotorCommandResult::CanWriteRejected || result == MotorCommandResult::TargetClamped)
                return reject();
            if (result != MotorCommandResult::CanWriteWouldBlock ||
                ++blocked_cycles_ >= 3 || std::any_of(last_sent_.begin(), last_sent_.end(),
                    [&](auto stamp) { return now-stamp >= 100ms; }))
                return PositionSend::Stop;
            return PositionSend::Interrupted;
        }
        const auto& actual = *transport_.last_position_[i];
        sent_[i] = true;
        last_torque_[i] = actual.feedforward_nm;
        last_sent_[i] = now;
        floated_ |= alpha[i] > 0;
    }
    blocked_cycles_ = 0;
    return PositionSend::Complete;
}

bool MotorSession::positionFullGains() const noexcept
{
    const auto& limits = position_setup_->limits;
    for (std::size_t i = 0; i < limits.axes.size(); ++i) {
        const auto& last = transport_.last_position_[i];
        if (!last || std::abs(last->kp_nm_rad - limits.axes[i].kp_nm_rad) > 500.0/65535 ||
            std::abs(last->kd_nm_s_rad - limits.axes[i].kd_nm_s_rad) > 5.0/65535)
            return false;
    }
    return true;
}

void MotorSession::runPosition(Clock::time_point now)
{
    modes_.executePosition(*this,now);
}

} // namespace raven_control::runtime
