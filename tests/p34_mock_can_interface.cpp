// Test-only transport. Never creates or opens a CAN socket.
#include "raven_control/hal/can_interface.hpp"
#include "raven_control/hal/mit_torque_codec.hpp"
#include <array>
#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <stdexcept>
#include <cmath>
namespace raven_control::hal {
namespace {
std::deque<CanFrame> pending;
std::array<bool,3> powered{};
std::array<double,3> q{};
void trace(const CanFrame& frame) {
    const char* path=std::getenv("RAVEN_P1_TEST_TRACE");if(!path)throw std::runtime_error("missing fake trace path");
    std::ofstream out(path,std::ios::app);out<<((frame.id>>24)&31)<<' '<<(frame.id&255);
    for(auto byte:frame.data)out<<' '<<unsigned(byte);out<<'\n';
}
unsigned word(const CanFrame& frame,unsigned i){return (frame.data[i]<<8)|frame.data[i+1];}
void put(CanFrame& f,unsigned i,unsigned v){f.data[i]=v>>8;f.data[i+1]=v&255;}
void readPose() {
    if(const auto* path=std::getenv("RAVEN_P34_POSE")){
        std::ifstream in(path);std::array<double,3> value{};if(in>>value[0]>>value[1]>>value[2])q=value;
    }
}
CanFrame operation(unsigned motor,unsigned mode) {
    CanFrame reply{(2U<<24)|(mode<<22)|(motor<<8)|0xFD,8,{}};
    put(reply,0,static_cast<unsigned>(std::lround((q[motor-1]/(4*3.14159265358979323846)+1)*32767.5)));
    put(reply,2,32767);put(reply,4,32767);put(reply,6,220);return reply;
}
}
CanInterface::CanInterface(const std::string& name,SocketMode mode):interface_name_(name) {
    if(mode!=SocketMode::Nonblocking || name.rfind("p34",0)!=0)throw std::runtime_error("test-only p34 device required");
}
CanInterface::~CanInterface()=default;
bool CanInterface::send(const CanFrame& frame){return sendDetailed(frame)==CanSendResult::Sent;}
CanSendResult CanInterface::sendDetailed(const CanFrame& frame) {
    const auto kind=(frame.id>>24)&31,motor=frame.id&255;
    if(motor<1 || motor>3 || frame.dlc!=8)throw std::runtime_error("malformed fake CAN frame");
    if(kind==3 || kind==4) {
        if(!std::all_of(frame.data.begin(),frame.data.end(),[](auto b){return b==0;}))throw std::runtime_error("nonzero power frame");
        powered[motor-1]=kind==3;
        if(kind==4)pending.push_back(operation(motor,0));
    } else if(kind==17) {
        const auto reg=frame.data[0]|(frame.data[1]<<8);
        if(reg!=0x7019 && reg!=0x701C && reg!=0x7005)throw std::runtime_error("forbidden parameter");
        CanFrame reply{(17U<<24)|(motor<<8)|0xFD,8,{}};reply.data[0]=frame.data[0];reply.data[1]=frame.data[1];
        if(reg!=0x7005) {
            if(reg==0x7019)readPose();
            const float value=reg==0x7019 ? q[motor-1] : 30;
            std::memcpy(reply.data.data()+4,&value,sizeof(value));
        }
        pending.push_back(reply);
    } else if(kind==1 && powered[motor-1]) {
        const double kp=word(frame,4)*500.0/65535,kd=word(frame,6)*5.0/65535;
        const double speed=(word(frame,2)/32767.5-1)*44;
        if(kp>60 || kd>3.5 || std::abs(speed)>.351)throw std::runtime_error("unsafe fake POSITION command");
        if(kp>0)q[motor-1]=(word(frame,0)/32767.5-1)*4*3.14159265358979323846;else readPose();
        pending.push_back(operation(motor,2));
    } else throw std::runtime_error("forbidden fake CAN command");
    trace(frame);return CanSendResult::Sent;
}
CanReceiveResult CanInterface::receive(CanFrame& frame,std::chrono::milliseconds) {
    if(pending.empty())return CanReceiveResult::Timeout;frame=pending.front();pending.pop_front();return CanReceiveResult::Received;
}
const std::string& CanInterface::interfaceName() const noexcept{return interface_name_;}
}
