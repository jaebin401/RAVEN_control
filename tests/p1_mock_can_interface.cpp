// Test-only definition of the Linux CAN interface. This file never opens a CAN device.
#include "raven_control/hal/can_interface.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <stdexcept>

namespace raven_control::hal {
namespace {

std::deque<CanFrame> pending;
bool transport_exception = false;
bool receive_error_reported = false;
std::array<bool,3> float_powered{};

void trace(const std::string& event)
{
    const char* path = std::getenv("RAVEN_P1_TEST_TRACE");
    if (path == nullptr)
        throw std::runtime_error("Test transport needs a trace path");
    std::ofstream out(path, std::ios::app);
    out << event << '\n';
}

bool startsWith(const std::string& name, const char* prefix)
{
    return name.rfind(prefix, 0) == 0;
}

}  // namespace

CanInterface::CanInterface(const std::string& interface_name, SocketMode mode)
    : interface_name_(interface_name)
{
    if (mode != SocketMode::Nonblocking)
        throw std::runtime_error("P1 must request a nonblocking CAN socket");
    trace("OPEN " + interface_name_);
    if (startsWith(interface_name_, "fail"))
        throw std::runtime_error("Mock CAN open failed");
}

CanInterface::~CanInterface() = default;

bool CanInterface::send(const CanFrame& frame)
{
    const auto type = (frame.id >> 24) & 31;
    const auto motor = frame.id & 0xFF;
    const std::uint16_t parameter = frame.data[0] | (std::uint16_t(frame.data[1]) << 8);
    const bool float_case = startsWith(interface_name_, "p2");
    const bool allowed_stop = type == 4 && frame.dlc == 8 &&
        std::all_of(frame.data.begin(), frame.data.end(), [](auto value) { return value == 0; });
    const bool allowed_read = type == 17 && frame.dlc == 8 &&
        (parameter == 0x7019 || parameter == 0x701C || (float_case && parameter == 0x7005)) &&
        std::all_of(frame.data.begin() + 2, frame.data.end(), [](auto value) { return value == 0; });
    const bool allowed_enable = float_case && type == 3 && frame.dlc == 8 &&
        std::all_of(frame.data.begin(),frame.data.end(),[](auto byte){return byte==0;});
    const auto velocity = (frame.data[2]<<8)|frame.data[3];
    const auto kd = (frame.data[6]<<8)|frame.data[7];
    const bool allowed_mit = float_case && type == 1 && frame.dlc == 8 && motor>=1 &&
        motor<=3 && float_powered[motor-1] && !frame.data[4] && !frame.data[5] &&
        (velocity==32767 || velocity==32768) && kd<=39321;
    if ((!allowed_stop && !allowed_read && !allowed_enable && !allowed_mit) || motor < 1 || motor > 3) {
        trace("FORBIDDEN");
        throw std::runtime_error("Unexpected P1 frame");
    }
    if (allowed_enable) {
        float_powered[motor-1]=true;
        trace("ENABLE " + std::to_string(motor));
        return true;
    }
    if (allowed_stop)
        float_powered[motor-1]=false;
    if (allowed_mit) {
        const auto torque=(frame.id>>8)&0xFFFF;
        trace(std::string(kd==0 && (torque==32767 || torque==32768) ? "ZERO " : "MIT ") +
              std::to_string(motor));
        CanFrame run{(2U<<24)|(2U<<22)|(motor<<8)|0xFD,8,
                     {0x7F,0xFF,0x7F,0xFF,0x7F,0xFF,0,220}};
        pending.push_back(run);
        return true;
    }
    trace(std::string(allowed_stop ? "STOP " : "READ ") + std::to_string(motor));
    if (allowed_read && startsWith(interface_name_, "crash"))
        transport_exception = true;
    if (startsWith(interface_name_, "silent"))
        return true;

    CanFrame reply;
    reply.dlc = 8;
    reply.id = (std::uint32_t(allowed_stop ? 2 : 17) << 24) | (motor << 8) | 0xFD;
    if (allowed_read) {
        reply.data[0] = frame.data[0];
        reply.data[1] = frame.data[1];
        const float value = parameter == 0x701C ? 30.0F : 0.0F;
        std::memcpy(reply.data.data() + 4, &value, sizeof(value));
    }
    pending.push_back(reply);
    return true;
}

CanSendResult CanInterface::sendDetailed(const CanFrame& frame)
{
    return send(frame) ? CanSendResult::Sent : CanSendResult::Error;
}

CanReceiveResult CanInterface::receive(CanFrame& frame, std::chrono::milliseconds)
{
    if (transport_exception) {
        transport_exception = false;
        throw std::runtime_error("Mock loop exception");
    }
    if (startsWith(interface_name_, "fault") && !receive_error_reported &&
        !pending.empty() && ((pending.front().id >> 24) & 31) == 17) {
        receive_error_reported = true;
        return CanReceiveResult::Error;
    }
    if (pending.empty())
        return CanReceiveResult::Timeout;
    frame = pending.front();
    pending.pop_front();
    return CanReceiveResult::Received;
}

const std::string& CanInterface::interfaceName() const noexcept
{
    return interface_name_;
}

}  // namespace raven_control::hal
