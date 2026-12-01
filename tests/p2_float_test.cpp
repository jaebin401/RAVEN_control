#include "raven_control/runtime/motor_session.hpp"
#include "raven_control/runtime/status_view.hpp"
#include "raven_control/input/keyboard_input.hpp"
#include "raven_control/hal/mit_torque_codec.hpp"
#include "raven_control/hal/rs02_operation_feedback.hpp"

#include <algorithm>
#include <atomic>
#include <thread>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <random>
#include <stdexcept>
#include <utility>
#include <unistd.h>

namespace raven_control::runtime {
struct MotorSessionWireTest {
    static hal::CanSendResult send(MotorSession& motors,const hal::CanFrame& frame)
    {
        return motors.transport_.sendDetailed(frame);
    }
    using PositionSend = MotorSession::PositionSend;
    static PositionSend sendPosition(MotorSession& motors,
        const std::array<control::PositionWirePermit, 3>& commands, Clock::time_point now)
    {
        return motors.sendPositionBatch(commands, {1, 1, 1}, now);
    }
    static void enable(MotorSession& motors) { motors.transport_.beginEnable(); }
    static void permit(MotorSession& motors, FloatPhase phase,
                       const control::FloatCommands& commands)
    {
        motors.transport_.permitMit(phase,commands);
    }
};
}

namespace {
using namespace raven_control;
using namespace raven_control::runtime;
using namespace std::chrono_literals;
using hal::CanFrame;
using hal::CanSendResult;
using hal::CanReceiveResult;
using dynamics::JointVector;

void expect(bool test, const char* message)
{
    if (!test)
        throw std::runtime_error(message);
}

unsigned type(const CanFrame& frame) { return (frame.id >> 24) & 31; }
unsigned parameter(const CanFrame& frame) { return frame.data[0] | (frame.data[1]<<8); }
unsigned target(const CanFrame& frame) { return frame.id & 255; }
bool zeroBytes(const CanFrame& frame)
{
    return std::all_of(frame.data.begin(), frame.data.end(), [](auto byte){return byte == 0;});
}
unsigned word(const CanFrame& frame, std::size_t at) { return (frame.data[at]<<8) | frame.data[at+1]; }
double kd(const CanFrame& frame) { return word(frame, 6)*5.0/65535; }
double torque(const CanFrame& frame)
{
    return hal::decodeRs02Torque(static_cast<std::uint16_t>(frame.id>>8));
}
bool zeroMit(const CanFrame& frame)
{
    return type(frame)==1 && word(frame,4)==0 && word(frame,6)==0 && std::abs(torque(frame)) < 0.0003;
}
std::uint16_t symmetric(double value, double scale)
{
    return static_cast<std::uint16_t>(std::lround((std::clamp(value/scale,-1.0,1.0)+1)*32767.5));
}
void put(CanFrame& frame, std::size_t index, unsigned value)
{
    frame.data[index] = value>>8;
    frame.data[index+1] = value&255;
}

struct Model final : dynamics::GravityModel {
    JointVector values{0.2, 1.49, -0.3};
    bool throws = false;
    JointVector compute(const JointVector&) const override
    {
        if (throws)
            throw std::runtime_error("fake gravity error");
        return values;
    }
};

config::MotorRuntimeConfig motors(bool calibrated=false)
{
    config::MotorRuntimeConfig cfg;
    cfg.gravity_compensation.enabled = true;
    cfg.gravity_compensation.dry_run = false;
    cfg.gravity_compensation.scale = 1;
    cfg.gravity_compensation.max_joint_torque_nm = {0.6, 2.2, 0.8};
    for (unsigned i=0; i<3; ++i) {
        config::JointMotorRuntimeConfig joint;
        joint.joint_name = joint_names[i];
        joint.motor_id = i+1;
        if(calibrated) {
            joint.position_sign = i==1 ? 1 : -1;
            joint.joint_to_motor_ratio = 1.2 + 0.15*i;
            joint.joint_zero_at_motor_rad = 0.15*(i+1);
        }
        joint.position_control.max_slew_rate_rad_s = 1;
        cfg.joints.push_back(joint);
    }
    return cfg;
}
safety::JointLimiterMap jointLimits()
{
    safety::JointLimiterMap limits;
    for (const auto* name : joint_names) {
        safety::JointLimitConfig axis;
        axis.joint_name = name;
        axis.hard_min_rad = -1;
        axis.hard_max_rad = 1;
        axis.soft_margin_rad = 0.1;
        axis.confirmed = true;
        limits.emplace(name, safety::JointLimiter(axis));
    }
    return limits;
}
config::FloatSetup setup()
{
    config::FloatSetup result;
    result.log_directory = std::filesystem::temp_directory_path().string();
    for (auto& wall : result.walls)
        wall = {-radians_per_degree, radians_per_degree, 33, 0.5, 2.97};
    config::validateFloatWalls(result, motors(), jointLimits());
    expect(result.reasons.empty(), "fixture FLOAT limits valid");
    result.model = std::make_unique<Model>();
    return result;
}

struct MockCan final : hal::CanTransport {
    struct Tx { Clock::time_point at; CanFrame frame; CanSendResult result; };
    explicit MockCan(const Clock::time_point& clock) : now(clock) {}
    const Clock::time_point& now;
    std::deque<std::pair<Clock::time_point, CanFrame>> in;
    std::vector<Tx> out;
    JointVector q{}, v{}, torque_sent{}, kd_sent{};
    JointVector sign{1,1,1}, ratio{1,1,1}, zero{};
    JointVector voltage{30,30,30}, temp{22,22,22};
    std::array<bool,3> powered{}, quiet{}, skip_mode{}, skip_reset{}, skip_voltage{};
    std::array<unsigned,3> mode{}, fault{};
    std::chrono::milliseconds delay{0};
    unsigned fail_type=0, fail_axis=0;
    CanSendResult fail_result = CanSendResult::WouldBlock;
    bool receive_error=false;
    bool position_wire_test=false;
    bool synthetic_torque=false;
    JointVector measured_torque{};

    void push(CanFrame frame, Clock::duration age={})
    {
        const auto at = now+age;
        const auto next = std::upper_bound(in.begin(),in.end(),at,
            [](auto t, const auto& item){return t < item.first;});
        in.insert(next,{at,frame});
    }

    static CanFrame feedback(unsigned i, unsigned mode, unsigned fault, double p, double v, double temp)
    {
        CanFrame reply{(2U<<24)|(mode<<22)|(fault<<16)|((i+1)<<8)|0xFD,8,{}};
        put(reply,0,symmetric(p,720*radians_per_degree));
        put(reply,2,symmetric(v,44));
        put(reply,4,32767);
        put(reply,6,static_cast<unsigned>(temp*10));
        return reply;
    }
    void sample()
    {
        for (unsigned i=0;i<3;++i)
            if (powered[i] && !quiet[i]) {
                auto frame=feedback(i,2,fault[i],sign[i]*ratio[i]*q[i]+zero[i],sign[i]*ratio[i]*v[i],temp[i]);
                if(synthetic_torque)put(frame,4,symmetric(measured_torque[i],17));
                push(frame);
            }
    }
    bool send(const CanFrame& frame) override { return sendDetailed(frame)==CanSendResult::Sent; }
    CanSendResult sendDetailed(const CanFrame& frame) override
    {
        const auto kind = type(frame);
        const auto id = target(frame);
        expect(id>=1 && id<=3 && frame.dlc == 8,"malformed frame reached fake wire");
        expect(kind==1 || kind==3 || kind==4 || kind==17,"forbidden frame reached fake wire");
        if (kind==3 || kind==4)
            expect(zeroBytes(frame),"Type 3/4 must be zero padded");
        if (kind==1 && !position_wire_test) {
            expect(word(frame,4)==0 && (word(frame,2)==32767 || word(frame,2)==32768)
                   && kd(frame)<=3 && std::abs(torque(frame)*ratio[id-1])<=config::float_absolute_torque_nm[id-1],
                   "unsafe wire MIT range");
        }
        const auto result = fail_type == kind && (fail_axis == id || fail_axis == 0)
            ? fail_result : CanSendResult::Sent;
        out.push_back({now,frame,result});
        if (result != CanSendResult::Sent)
            return result;
        const auto i=id-1;
        if (kind==4) {
            powered[i]=false;
            if (!skip_reset[i])
                push(feedback(i,0,0,q[i],v[i],temp[i]),delay);
        } else if (kind==3) {
            powered[i]=true;
        } else if (kind==1) {
            expect(powered[i],"MIT reached motor before enable");
            torque_sent[i]=torque(frame)*sign[i]*ratio[i];
            kd_sent[i]=kd(frame);
        } else {
            const auto reg = parameter(frame);
            expect(reg==0x7019 || reg==0x701C || reg==0x7005,"unexpected read register");
            if ((reg==0x7005 && skip_mode[i]) || (reg==0x701C && skip_voltage[i]))
                return result;
            CanFrame reply{(17U<<24)|(id<<8)|0xFD,8,{}};
            reply.data[0]=frame.data[0];
            reply.data[1]=frame.data[1];
            if (reg==0x7005)
                reply.data[4] = mode[i];
            else {
                const float value=reg==0x7019 ? sign[i]*ratio[i]*q[i]+zero[i] : voltage[i];
                std::memcpy(reply.data.data()+4,&value,sizeof(value));
            }
            push(reply,delay);
        }
        return result;
    }
    CanReceiveResult receive(CanFrame& data, std::chrono::milliseconds) override
    {
        if (receive_error) {
            receive_error=false;
            return CanReceiveResult::Error;
        }
        if (in.empty() || in.front().first>now)
            return CanReceiveResult::Timeout;
        data=in.front().second;
        in.pop_front();
        return CanReceiveResult::Received;
    }
    std::size_t count(unsigned kind, unsigned reg=0) const
    {
        return std::count_if(out.begin(),out.end(),[&](const auto& tx){
            return type(tx.frame)==kind && (!reg || parameter(tx.frame)==reg);
        });
    }
};

config::PositionSetup positionFixture(const config::FloatSetup& float_setup, bool enabled)
{
    config::PositionSetup result;
    if (!enabled)
        return result;
    safety::StandGeometry geometry;
    geometry.required_clearance_m = 0.035;
    geometry.access_j1_rad = -30 * radians_per_degree;
    geometry.boxes.push_back({{-0.18, 0, 0.0405}, {0.06, 0.08, 0.081}, 0});
    geometry.links[0].push_back({{0,-0.027,0}, {-0.235,-0.027,0}, 0.050});
    geometry.links[1].push_back({{0,-0.027,0.020}, {0.180,-0.027,0.040}, 0.070});
    safety::StandKinematics kinematics{};
    kinematics.parent_to_joint[0].translation = {0,0,0.0504};
    kinematics.parent_to_joint[1].translation = {0,0.027,0.070};
    kinematics.parent_to_joint[2].translation = {-0.225,-0.000025,-0.000075};
    kinematics.axes = {{{0,0,-1}, {0,-1,0}, {0,-1,0}}};
    result.stand.emplace(geometry, kinematics);
    result.model = float_setup.model.get();
    result.gravity_scale = 1;
    result.limits.axes = {{{-.9, .9, .35, 40, 3.5, .6, 3.2},
                           {-.9, .9, .35, 60, 3.5, 2.2, 5.5},
                           {-.9, .9, .35, 30, 2.5, .8, 3.5}}};
    return result;
}

std::ostream* comparison_trace = nullptr;
bool comparison_supervised=false;

struct Fixture {
    config::FloatSetup config = setup();
    logging::ControlLog log{config.log_directory};
    Clock::time_point now{2s};
    config::MotorRuntimeConfig motor_cfg;
    config::PositionSetup position_setup;
    MotorSession session;
    MockCan* can;
    explicit Fixture(std::chrono::milliseconds delay={}, bool calibrated=false,
                     bool use_log=true, logging::ControlLog* alternate_log=nullptr,
                     bool supervised=false)
        : motor_cfg(motors(calibrated)), position_setup(positionFixture(config, supervised || (comparison_supervised && !calibrated))),
          session(motor_cfg,jointLimits(),[this]{return now;},
            &config,use_log ? (alternate_log ? alternate_log : &log) : nullptr, &position_setup)
    {
        auto fake=std::make_unique<MockCan>(now);
        can=fake.get();
        can->delay=delay;
        can->position_wire_test=supervised;
        for(unsigned i=0;i<3;++i) {
            can->sign[i]=motor_cfg.joints[i].position_sign;
            can->ratio[i]=motor_cfg.joints[i].joint_to_motor_ratio;
            can->zero[i]=motor_cfg.joints[i].joint_zero_at_motor_rad;
        }
        if (comparison_trace)
            *comparison_trace<<"session\n";
        session.start(std::move(fake),now);
        tick();
    }

    ~Fixture()
    {
        if (comparison_trace)
            captureTrace();
    }

    RobotState view() const { return session.state(now); }
    FloatPhase phase() const { return view().float_phase; }
    Model& model() { return static_cast<Model&>(*config.model); }
    void tick(Clock::duration dt=20ms, FloatInputs input={}, bool sample=true)
    {
        now+=dt;
        session.modes().beforePoll(session,now);
        if(sample)
            can->sample();
        session.poll();
        auto plan=session.modes().planFloat(session,input,now);
        if (!plan.float_owned)
            plan.off=OffRequests{input.stop,false,input.quit || input.disconnected || bool(input.term)};
        switch (plan.stage) {
        case Stage::Off: session.runOff(plan,now); break;
        case Stage::Enabling: session.enableOrSendZero(plan.activate,now); break;
        case Stage::Float: session.runFloat(plan.commands,now); break;
        case Stage::Position: session.runPosition(now); break;
        case Stage::SafeDescent: session.sendDescent(now); break;
        case Stage::Stopping: session.runStopping(plan,now); break;
        }
        session.modes().finishCycle(session,plan,now);
        if (comparison_trace)
            captureTrace();
    }

    void captureTrace()
    {
        auto& out=*comparison_trace;
        const auto micros=[](auto stamp) {
            return std::chrono::duration_cast<std::chrono::microseconds>(stamp.time_since_epoch()).count();
        };
        for (; traced < can->out.size(); ++traced) {
            const auto& tx=can->out[traced];
            out<<micros(tx.at)<<' '<<tx.frame.id<<' '<<unsigned(tx.frame.dlc)<<' '
               <<static_cast<unsigned>(tx.result);
            for (auto value : tx.frame.data)
                out<<' '<<unsigned(value);
            out<<'\n';
        }
        const auto state=view();
        out<<"cycle "<<micros(now)<<' '<<static_cast<unsigned>(state.float_phase)<<' '
           <<std::hexfloat<<state.float_alpha<<std::defaultfloat<<' '
           <<state.exit_requested<<' '<<state.stop_confirmed<<' '<<state.fault_latched<<'\n'
           <<formatStatus({now,state,{},"",{}})<<'\n';
    }

    std::size_t traced = 0;

    void wait(Clock::duration elapsed)
    {
        while(elapsed>0ms) {
            const auto step = std::min(elapsed,Clock::duration{20ms});
            tick(step);
            elapsed-=step;
        }
    }
    void prepare()
    {
        FloatInputs request;
        request.request_float=true;
        tick(20ms,request);
        for(unsigned k=0;k<80 && !view().float_prompt;++k)
            tick();
    }
    void confirm(Clock::duration wait_before=0ms)
    {
        const auto prompt=view().float_prompt;
        expect(bool(prompt),"visible confirmation expected");
        session.modes().armFloatPrompt(prompt->id,now);
        wait(wait_before);
        FloatInputs y;
        y.confirm=true;
        tick(20ms,y);
    }
    void startFloat()
    {
        prepare();
        confirm(500ms);
        expect(phase()==FloatPhase::Enabling,"Y enable handshake");
        wait(920ms);
        expect(phase()==FloatPhase::Float,"nominal FLOAT after ramp");
    }
    void offRequest()
    {
        FloatInputs off;
        off.request_off=true;
        tick(20ms,off);
    }
};

void expectNoEnable(const Fixture& f)
{
    expect(f.can->count(3)==0 && f.can->count(1)==0,"unexpected enable or MIT");
}

void testE1()
{
    for (unsigned condition=0; condition<7; ++condition) {
        Fixture f;
        switch(condition) {
        case 0:f.can->q[1]=4*radians_per_degree;break;
        case 1:f.can->q[1]=2*radians_per_degree;break;
        case 2:f.can->skip_reset[1]=true;break;
        case 3:f.can->voltage[1]=32;break;
        case 4:f.can->voltage[1]=23.999;break;
        case 5:f.can->voltage[1]=NAN;break;
        case 6:f.can->q[1]=NAN;break;
        }
        f.prepare();
        if (f.view().float_prompt)
            std::cerr << "preview condition unexpectedly enabled: " << condition << '\n';
        expect(!f.view().float_prompt,"unsafe preparation cannot display enable confirmation");
        expectNoEnable(f);
    }
    Fixture f;
    f.can->voltage={24,24,24};
    f.prepare();
    expect(f.view().float_prompt.has_value(),"24 V is accepted");
    Fixture motion;
    FloatInputs start; start.request_float=true;
    motion.tick(20ms,start);
    for(unsigned i=0;i<40;++i) {
        motion.can->q[1]=(i%2 ? .8 : -.8)*radians_per_degree;
        motion.tick();
        expect(!motion.view().float_prompt,"fresh moving samples are not stable");
    }
}

void testE5()
{
    for (unsigned mode : {1U,2U,3U,5U,255U}) {
        Fixture f;
        f.can->skip_mode[1] = mode==255;
        f.can->mode[1]=mode;
        f.prepare();
        expect(!f.view().float_prompt && f.can->count(17,0x7005)>0,"non-MIT mode locks enable");
        expectNoEnable(f);
    }
    Fixture stale;
    stale.prepare();
    expect(bool(stale.view().float_prompt),"all modes arrive");
    stale.can->skip_mode.fill(true);
    stale.wait(1060ms);
    expect(!stale.view().float_prompt,"expired mode response cannot authorize enable");
    expectNoEnable(stale);
    Fixture premature;
    premature.can->skip_mode.fill(true);
    for(unsigned i=0;i<3;++i)
        premature.can->push({(17U<<24)|((i+1)<<8)|0xFD,8,{0x05,0x70}});
    premature.prepare();
    expect(!premature.view().float_prompt,"responses from before STOP confirmation ignored");
    expectNoEnable(premature);
}

void testE6()
{
    for (auto delay : {20ms, 40ms}) {
        Fixture f(delay);
        f.startFloat();
        expect(f.can->count(17,0x7019)>=40 && f.can->count(17,0x701C)>=9,
               "periodic angle and voltage requests continued with delayed replies");
        for (unsigned reg : {0x7019U,0x701CU}) {
            std::optional<Clock::time_point> last;
            for (const auto& tx : f.can->out) {
                if (type(tx.frame)!=17 || target(tx.frame)!=1 || parameter(tx.frame)!=reg)
                    continue;
                // The first fast request marks the transition from the
                // existing P1 schedule to the faster P2 schedule.
                if (last && tx.at > Clock::time_point{2040ms})
                    expect(tx.at-*last>=(reg==0x7019 ? 20ms : 200ms),"catch-up telemetry requests");
                last=tx.at;
            }
        }
    }
}

void testE2()
{
    for (int which=0;which<4;++which) {
        Fixture f;
        f.prepare();
        expect(bool(f.view().float_prompt),"enable prompt expected");
        FloatInputs input;
        input.confirm=true;
        if (which!=0)
            f.session.modes().armFloatPrompt(f.view().float_prompt->id,f.now);
        if (which>=2)
            f.wait(500ms);
        if (which==2)
            input.stop=true;
        if (which==3) {
            f.can->q[1]=radians_per_degree*2;
            CanFrame changed{(17U<<24)|(2U<<8)|0xFD,8,{0x19,0x70}};
            const float moved = f.can->q[1];
            std::memcpy(changed.data.data()+4,&moved,sizeof(moved));
            f.can->push(changed,20ms);
        }
        f.tick(20ms,input);
        expectNoEnable(f);
    }
    Fixture expired;
    expired.prepare();
    expired.session.modes().armFloatPrompt(expired.view().float_prompt->id,expired.now);
    expired.wait(5s);
    FloatInputs late; late.confirm=true;
    expired.tick(20ms,late);
    expectNoEnable(expired);
    input::KeyParser parser;
    const auto t=Clock::time_point{1s};
    expect(parser.parse("Y",t).commands.size()==1 &&
           parser.parse("Y",t+2499ms).commands.empty() &&
           parser.parse("Y",t+4999ms).commands.size()==1,"Y holdoff boundary");
    expect(parser.parse("\x1b[200~2Y",t+6s).commands.empty(),"bracketed paste cannot arm");
    expect(parser.parse("2Y",t+7s).commands.empty(),"split bracketed paste cannot arm");
    input::KeyParser burst;
    expect(burst.parse("\x1b[200~ 2Y",t).stop,"STOP retains priority in a bracketed paste");
    expect(burst.parse("2Y",t+1s).commands.empty(),"later fragment of rejected paste is still ignored");
    expect(burst.parse("\x1b[201~",t+2s).commands.empty(),"paste end not a command");
    (void)burst.parse("",t+3s);
    expect(burst.parse("2",t+3s).commands.size()==1,"fresh button works again after paste");
}

void testE3()
{
    Fixture f;
    f.prepare();
    f.confirm(500ms);
    const auto& frames=f.can->out;
    const auto first=std::find_if(frames.begin(),frames.end(),[](auto& tx){return type(tx.frame)==3;});
    expect(first!=frames.end() && frames.end()-first>=6,"enable followed by three MIT");
    const auto first_index=static_cast<std::size_t>(first-frames.begin());
    for(unsigned i=0;i<6;++i)
        expect(first[i].at==first->at && (i<3 ? type(first[i].frame)==3 : zeroMit(first[i].frame)),
               "same-call enable and 0 commands");
    f.can->quiet[2]=true;
    f.wait(100ms);
    expect(f.phase()==FloatPhase::Enabling,"wait for all three Run reports");
    for(auto i=first_index;i<frames.size();++i)
        if(type(frames[i].frame)==1)
            expect(zeroMit(frames[i].frame),"only zeros until Run is confirmed");
}
void testE4()
{
    for (unsigned type : {1U,3U}) for (unsigned id : {1U,2U,3U}) {
        Fixture f;
        f.prepare();
        f.can->fail_type=type;
        f.can->fail_axis=id;
        f.confirm(500ms);
        expect(f.phase()==FloatPhase::Stopping && f.view().fault_latched,"enable transaction failure stops");
    }
    for (unsigned condition=0;condition<4;++condition) {
        Fixture f;
        f.prepare();
        f.confirm(500ms);
        if (condition==0) f.can->quiet[2]=true;
        if (condition==1) f.can->fault[2]=1;
        if (condition==2) f.can->q[2]=2*3.141592653589793;
        if (condition==3) f.can->temp[2]=60;
        f.wait(220ms);
        expect(!f.session.powersMayBeOn() && f.view().fault_latched,"Run verification failure stops");
        for(const auto& tx:f.can->out)
            if(type(tx.frame)==1) expect(zeroMit(tx.frame),"no compensation after invalid Run");
    }
    Fixture transient;
    transient.prepare();
    transient.confirm(500ms);
    transient.can->push(MockCan::feedback(1,2,0,0,0,60));
    transient.tick(); // Valid subsequent Type 2 records follow in the same queue.
    expect(transient.view().fault_latched && transient.phase()==FloatPhase::Stopping,
           "the first invalid Run sample cannot be overwritten");
}

void testF1()
{
    for(const bool calibrated : {false,true}) {
        Fixture f(0ms,calibrated);
        f.startFloat();
        expect(std::abs(f.can->torque_sent[1]-1.49)<0.001 && f.can->kd_sent[1]==0,
               "full gravity-only command");
        expect(std::abs(f.can->torque_sent[2]+0.3)<0.001,"signed joint gravity");
        expect(f.can->count(1)%3==0,"each successful run cycle has three commands");
        std::array<double,3> last{};
        for(const auto& tx:f.can->out) {
            if(type(tx.frame)!=1)
                continue;
            const auto i=target(tx.frame)-1;
            const auto actual=torque(tx.frame)*f.can->sign[i]*f.can->ratio[i];
            expect(std::abs(actual-last[i])<0.065,"no abrupt torque step in 20 ms ramp");
            last[i]=actual;
        }
    }
}

void testF2()
{
    for (int mode=0;mode<3;++mode) {
        Fixture f;
        f.startFloat();
        const auto stops=f.can->count(4);
        if (mode==0) f.model().values[1]=3;
        if (mode==1) f.model().values[1]=INFINITY;
        if (mode==2) f.model().throws=true;
        f.tick();
        expect(f.phase()==(mode==0 ? FloatPhase::Damped : FloatPhase::Descent) &&
               f.can->count(4)==stops,"limit/model error retains active safe handling");
    }
}

void testWall()
{
    Fixture f;
    f.startFloat();
    expect(f.can->kd_sent[1]==0,"home has no wall damping");
    for(double sign : {-1.,1.}) {
        for(double q : {0.5,1.05,1.3,2.1}) {
            f.can->q[1]=sign*q*radians_per_degree;
            f.tick();
            if(q>1) {
                expect(f.can->kd_sent[1]>=2.97-5.0/65535,"encoded wall kd below validated limit");
                expect(sign*(f.can->torque_sent[1]-1.49)<0,"wall pushes the arm inward");
            }
        }
    }
}
void testO1()
{
    Fixture f;
    f.startFloat();
    f.can->q[1]=0.1;
    f.wait(360ms);
    f.offRequest();
    expect(!f.view().float_prompt,"no OFF prompt outside stand");
    f.can->q[1]=0;
    f.wait(360ms);
    f.offRequest();
    f.confirm();
    expect(f.phase()==FloatPhase::SupportDamping,"support check starts");
    f.wait(2900ms);
    expect(f.phase()==FloatPhase::Off && f.view().stop_confirmed,"normal OFF after all Reset");
    Fixture changed;
    changed.startFloat();
    changed.offRequest();
    changed.can->q[1]=0.02;
    changed.confirm();
    expect(changed.phase()==FloatPhase::Float && !changed.view().float_prompt,
           "support confirmation cannot use previous position");
    Fixture no_reset;
    no_reset.startFloat();
    no_reset.offRequest();
    no_reset.confirm();
    no_reset.can->skip_reset[1]=true;
    no_reset.wait(4s);
    expect(no_reset.phase()==FloatPhase::Stopping && !no_reset.view().stop_confirmed,
           "missing Reset cannot report OFF");
}
void testO2()
{
    for(bool missing : {false,true}) {
        Fixture f;
        f.startFloat();
        f.offRequest();
        f.confirm();
        f.wait(500ms);
        if(missing)
            f.can->quiet[1]=true;
        else
            f.can->q[1]=0.03;
        f.wait(100ms);
        expect(f.phase()==(missing ? FloatPhase::Descent : FloatPhase::Restore),
               "support failure recovery");
    }
}
void testO3()
{
    for(double initial : {0.0,0.5,1.0,1.5,3.0}) {
        Fixture f;
        f.model().values[1]=-1.49;
        f.startFloat();
        f.can->q[1]=initial*radians_per_degree;
        f.wait(360ms);
        const auto stops=f.can->count(4);
        f.offRequest();
        const bool accepted = f.view().float_prompt.has_value();
        if(accepted)
            f.confirm();
        bool restored=false;
        // Unsupported load: motor feedforward and damping are the only
        // simulated actuator inputs. No stand reaction is applied.
        constexpr double inertia=0.2, step=0.02, gravity=1.49, friction=0.216;
        for(unsigned k=0;k<180;++k) {
            double velocity=f.can->v[1];
            double force=gravity+f.can->torque_sent[1]; // Gravity acts toward positive angle.
            force-=f.can->kd_sent[1]*velocity;
            const double friction_force=std::abs(velocity)<1e-5
                ? std::clamp(force,-friction,friction) : std::copysign(friction,velocity);
            velocity += (force-friction_force)/inertia*step;
            f.can->q[1] += velocity*step;
            f.can->v[1] = velocity;
            f.tick();
            restored |= f.phase()==FloatPhase::Restore;
        }
        expect(initial<1 ? (accepted && restored) : !accepted,
               "unbraced test aborts or refuses support check");
        expect(f.can->count(4)==stops && f.phase()!=FloatPhase::Off,
               "unsupported arm must not be switched off");
        std::cout<<"P2-O3 unbraced start_deg="<<initial<<" final_rad="<<f.can->q[1]<<"\n";
    }
}
void testO4()
{
    // Integrate an unbraced J1 from the actual delivered commands. The stand
    // reaction is zero. Use 1 ms steps for static and kinetic Coulomb friction.
    const auto step = [](Fixture& f, auto duration, FloatInputs input = {}) {
        for (auto elapsed = 0ms; elapsed < duration; elapsed += 1ms) {
            auto& v = f.can->v[1];
            const double load = 1.49 + f.can->torque_sent[1] - f.can->kd_sent[1]*v;
            if (v == 0 && std::abs(load) <= 0.216)
                continue;
            const double next = v + (load - std::copysign(0.216, v == 0 ? load : v))*0.001/0.2;
            v = v*next < 0 && std::abs(load) <= 0.216 ? 0 : next;
            f.can->q[1] += v*0.001;
        }
        f.tick(duration, input);
    };
    bool passed = true;
    for (const auto* name : {"normal", "STOP", "voltage", "blocked", "STOP+blocked",
                            "STOP twice", "quit", "heat", "gravity limit", "loop delay",
                            "stale", "250 ms", "hard limit", "overspeed", "model",
                            "disconnect", "fault", "CAN error", "3 blocked", "100 ms blocked"}) {
        const std::string_view scenario{name};
        Fixture f;
        f.config.walls[1].min_rad = -10*radians_per_degree;
        f.config.walls[1].max_rad = 10*radians_per_degree;
        f.model().values[1] = -1.49;
        f.startFloat();
        const auto stops = f.can->count(4);
        f.offRequest();
        f.confirm();
        for (unsigned i=0; i<120 && f.phase()!=FloatPhase::Restore; ++i) {
            FloatInputs input;
            input.stop = scenario=="STOP twice" && f.view().float_alpha < 0.8;
            step(f,20ms,input);
        }
        expect(f.phase()==FloatPhase::Restore, "unbraced support test enters Restore");
        const double start = f.can->q[1];
        const bool hard_stop = scenario=="fault" || scenario=="CAN error" ||
            scenario=="3 blocked" || scenario=="100 ms blocked";
        const bool descent = scenario=="stale" || scenario=="250 ms" ||
            scenario=="hard limit" || scenario=="overspeed" || scenario=="model" ||
            scenario=="disconnect";
        bool alpha_frozen = true;
        bool all_axes_complete = false;
        bool warning_seen = false;
        for (unsigned cycle=1; cycle<=24; ++cycle) {
            FloatInputs input;
            auto dt = 20ms;
            if ((scenario=="STOP" && cycle==3) ||
                (scenario=="STOP+blocked" && cycle>=3 && cycle<=7) ||
                (scenario=="STOP twice" && cycle==6))
                input.stop = true;
            if (scenario=="quit" && cycle==3) input.quit = true;
            if (scenario=="disconnect" && cycle==3) input.disconnected = true;
            if (cycle==3) {
                if (scenario=="heat") f.can->temp[1]=60;
                if (scenario=="gravity limit") f.config.gravity_limit_nm[1]=1.4;
                if (scenario=="loop delay") dt=61ms;
                if (scenario=="250 ms") dt=250ms;
                if (scenario=="hard limit") f.can->q[1]=1.01;
                if (scenario=="model") f.model().throws=true;
                if (scenario=="fault") f.can->fault[1]=1;
                if (scenario=="CAN error") f.can->receive_error=true;
                if (scenario=="stale") { f.can->quiet[1]=true; dt=61ms; }
                if (scenario=="voltage") {
                    const float volts=32.5f;
                    f.can->voltage[1]=volts;
                    CanFrame reply{(17U<<24)|(2U<<8)|0xFD,8,{0x1C,0x70}};
                    std::memcpy(reply.data.data()+4,&volts,sizeof(volts));
                    f.can->push(reply);
                }
            }
            if (scenario=="overspeed" && cycle>=3) f.can->v[1]=3;
            f.can->fail_axis=3;
            f.can->fail_type =
                (scenario=="blocked" && cycle==10) ||
                (scenario=="STOP+blocked" && (cycle==3 || cycle==4)) ||
                (scenario=="3 blocked" && cycle>=3) ||
                (scenario=="100 ms blocked" && cycle>=3) ? 1U : 0U;
            if (scenario=="100 ms blocked" && cycle==4) dt=80ms;
            const auto before = f.view().float_alpha;
            const auto first_frame = f.can->out.size();
            step(f,dt,input);
            const auto view=f.view();
            if (f.phase()==FloatPhase::Damped) {
                const auto frames = std::count_if(f.can->out.begin()+first_frame, f.can->out.end(),
                    [](const auto& tx){ return type(tx.frame)==1 && tx.result==CanSendResult::Sent; });
                all_axes_complete = frames==3;
            }
            if (f.can->fail_type && f.phase()==FloatPhase::Restore)
                alpha_frozen &= view.float_alpha==before;
            warning_seen |= view.float_notice.find("중력 한도")!=std::string::npos;
            if (f.phase()==FloatPhase::Descent || f.phase()==FloatPhase::CompensationInterrupted ||
                f.phase()==FloatPhase::Stopping || f.phase()==FloatPhase::Damped)
                break;
        }
        const auto view=f.view();
        const bool ok = hard_stop ? (f.phase()==FloatPhase::Stopping && view.fault_latched &&
                                    f.can->count(4)>stops)
                       : descent ? (f.phase()==FloatPhase::Descent && f.can->count(4)==stops)
                       : f.phase()==FloatPhase::Damped && view.float_alpha==1 &&
                         f.can->count(4)==stops && alpha_frozen && all_axes_complete &&
                         (scenario!="quit" || view.exit_requested) &&
                         (scenario!="gravity limit" || warning_seen);
        std::cout<<"P2-O4 "<<name<<" phase="<<static_cast<int>(f.phase())
                 <<" alpha="<<view.float_alpha<<" travel_deg="<<(f.can->q[1]-start)/radians_per_degree
                 <<" "<<(ok ? "PASS" : "FAIL")<<'\n';
        passed &= ok;
        if (ok && (scenario=="STOP" || scenario=="STOP twice" || scenario=="STOP+blocked")) {
            f.can->v[1]=0.4;
            f.wait(299ms);
            passed &= f.phase()==FloatPhase::Damped;
            f.tick(1ms);
            passed &= f.phase()==FloatPhase::Descent;
        }
    }
    for (const double alpha : {0.95, 0.85, 0.75}) {
        Fixture f;
        f.config.walls[1].min_rad = -10*radians_per_degree;
        f.config.walls[1].max_rad = 10*radians_per_degree;
        f.model().values[1] = -1.49;
        f.startFloat();
        const auto stops=f.can->count(4);
        f.offRequest();
        f.confirm();
        for (unsigned i=0; i<120 && f.view().float_alpha>alpha; ++i)
            step(f,20ms);
        expect(f.phase()==FloatPhase::RampDown,"unbraced support test reaches requested alpha");
        f.can->fail_type=1;
        f.can->fail_axis=2;
        step(f,20ms);
        expect(f.phase()==FloatPhase::Restore,"support-test send blockage enters Restore");
        f.can->fail_type=0;
        for (unsigned i=0; i<20 && f.phase()==FloatPhase::Restore; ++i)
            step(f,20ms);
        expect(f.phase()==FloatPhase::Damped && f.view().float_alpha==1 &&
               f.can->count(4)==stops,"support-test blockage restores full compensation");
    }
    expect(passed, "Restore safety, all-axis completion and STOP timer");
}

void testS1()
{
    Fixture f;
    f.startFloat();
    FloatInputs stop;
    stop.stop=true;
    f.offRequest();
    expect(bool(f.view().float_prompt),"initial support confirmation");
    for(int i=0;i<15;++i)
        f.tick(20ms,stop);
    expect(f.phase()==FloatPhase::Damped && !f.view().float_prompt && f.can->kd_sent[1]==3,
           "STOP cancels and damps even while repeated");
    Fixture before_compensation;
    before_compensation.prepare();
    before_compensation.confirm(500ms);
    before_compensation.tick(20ms,stop);
    expect(before_compensation.phase()==FloatPhase::Stopping,"STOP before ramp stops");
    Fixture in_ramp;
    in_ramp.prepare();
    in_ramp.confirm(500ms);
    in_ramp.wait(120ms);
    in_ramp.tick(20ms,stop);
    expect(in_ramp.phase()==FloatPhase::Descent,"STOP in ramp without verified support descends");
}
void testS2()
{
    Fixture f;
    f.startFloat();
    FloatInputs stop;
    stop.stop=true;
    f.tick(20ms,stop);
    f.can->v[1]=0.4;
    f.wait(300ms);
    expect(f.phase()==FloatPhase::Descent,"continued speed after STOP");
    Fixture fast;
    fast.startFloat();
    fast.can->v[1]=1.6;
    fast.tick();
    fast.tick(20ms,{},false);
    expect(fast.phase()!=FloatPhase::Descent,"same sample cannot count twice");
    fast.tick();
    expect(fast.phase()==FloatPhase::Descent,"two new over-speed samples");
}
void testD1()
{
    for(int id : {0,1,2,3}) {
        Fixture f;
        f.startFloat();
        if(id==3) f.can->quiet.fill(true); else f.can->quiet[id]=true;
        const auto count=f.can->count(4);
        f.wait(270ms);
        expect(f.phase()==FloatPhase::Descent,"missing Type 2 reaches descent");
        f.wait(500ms);
        expect(f.can->count(4)==count && f.can->kd_sent[1]==3 &&
               std::abs(f.can->torque_sent[1])<0.0003,"descent completes torque ramp");
    }
}
void testD2()
{
    Fixture f;
    f.startFloat();
    f.can->q[1]=1.05;
    f.tick();
    expect(f.phase()==FloatPhase::Descent,"hard limit enters descent");
    f.can->q[1]=0.1;
    f.wait(650ms);
    expect(f.phase()==FloatPhase::Descent,"no automatic recovery");
    f.offRequest();
    f.confirm();
    f.tick();
    expect(f.phase()==FloatPhase::Off && f.view().stop_confirmed,"operator support stops away from zero");
}
void testD3()
{
    for(unsigned error : {0U,1U,2U}) {
        Fixture f;
        f.startFloat();
        const auto count=f.can->count(4);
        if(error==0) f.can->fault[1]=1;
        if(error==1) {
            f.can->quiet[1]=true;
            f.can->push(MockCan::feedback(1,0,0,0,0,20));
        }
        if(error==2) f.can->receive_error=true;
        f.tick();
        expect(f.can->count(4)==count+3 && f.view().fault_latched &&
               f.phase()==FloatPhase::Stopping && !f.view().stop_confirmed,
               "report or receive fault stops immediately but is unconfirmed");
    }
}
void testFaultWhileTransitioning()
{
    for (const auto at : {0ms, 120ms, 550ms, 950ms}) {
        Fixture f;
        f.prepare();
        f.confirm(500ms);
        f.wait(at);
        expect(f.session.powersMayBeOn(),"phase can send commands before injected fault");
        const auto previous_stops=f.can->count(4);
        f.can->fault[0]=1;
        f.tick();
        expect(f.can->count(4)==previous_stops+3 && f.view().fault_latched &&
               f.phase()==FloatPhase::Stopping,"fault cannot be postponed during any enable ramp");
    }
    for (const auto at : {0ms, 380ms, 2380ms}) {
        Fixture f;
        f.startFloat();
        f.offRequest();
        f.confirm();
        f.wait(at);
        expect(f.session.powersMayBeOn(),"support phase can command before injected fault");
        const auto previous_stops=f.can->count(4);
        f.can->fault[0]=1;
        f.tick();
        expect(f.can->count(4)==previous_stops+3 && f.view().fault_latched &&
               f.phase()==FloatPhase::Stopping,"fault cannot be postponed during support");
    }
    Fixture f;
    f.startFloat();
    f.can->q[1]=1.05;
    f.tick();
    expect(f.phase()==FloatPhase::Descent,"extreme position starts descent");
    const auto previous_stops=f.can->count(4);
    f.can->fault[0]=1;
    f.tick();
    expect(f.can->count(4)==previous_stops+3 && f.view().fault_latched,
           "motor fault also stops from descent");
}

void testT1()
{
    Fixture f;
    f.startFloat();
    f.tick(60ms);
    expect(f.phase()==FloatPhase::Float,"60-ms inclusive");
    f.tick(61ms);
    expect(f.phase()==FloatPhase::Damped,"late loop damping");
    f.tick(250ms);
    expect(f.phase()==FloatPhase::Descent,"stale RX backlog ignored on large delay");
}
void testT2T3()
{
    Fixture f;
    f.startFloat();
    f.can->q[1]=0.025;
    f.tick();
    const double active=f.can->torque_sent[1];
    f.can->quiet[1]=true;
    f.tick(60ms);
    expect(f.phase()==FloatPhase::Float,"60 ms sample still acceptable");
    f.tick(1ms);
    expect(f.phase()==FloatPhase::Damped,"61 ms sample damping");
    f.wait(60ms);
    expect(std::abs(f.can->torque_sent[1]-1.49)<0.001 && active<f.can->torque_sent[1],
           "last wall torque decays to zero");
    f.can->quiet[1]=false;
    f.wait(60ms);
    expect(std::abs(f.can->torque_sent[1]-1.49)<0.001,"no re-enable while still in wall");
    f.can->q[1]=0;
    f.tick();
    f.can->q[1]=0.025;
    f.tick();
    expect(f.phase()==FloatPhase::Damped && f.can->torque_sent[1]<1.49,
           "new in-range sample re-arms wall but not FLOAT");
}
void testN1()
{
    for (unsigned i : {1U,2U,3U}) {
        Fixture f;
        f.startFloat();
        const auto stops=f.can->count(4);
        f.can->fail_type=1;
        f.can->fail_axis=i;
        f.tick();
        f.tick();
        expect(f.can->count(4)==stops && f.phase()==FloatPhase::Damped,
               "first 2 transient retries must stay active");
        f.tick();
        expect(f.can->count(4)==stops+3 && f.view().fault_latched,
               "third transient failure stops");
    }
    Fixture deadline;
    deadline.startFloat();
    deadline.can->fail_type=1;
    deadline.can->fail_axis=3;
    deadline.tick(100ms);
    expect(deadline.phase()==FloatPhase::Stopping,"100 ms failed axis stops on first blocked cycle");
    Fixture descent;
    descent.startFloat();
    descent.can->q[1]=1.05;
    descent.tick();
    const auto stop_count=descent.can->count(4);
    descent.can->fail_type=1;
    descent.can->fail_axis=2;
    descent.tick();
    descent.tick();
    expect(descent.phase()==FloatPhase::Descent && descent.can->count(4)==stop_count,
           "brief blockage during descent continues descent");
    descent.tick();
    expect(descent.phase()==FloatPhase::Stopping,"persistent blocked descent stops");
    Fixture fatal;
    fatal.startFloat();
    fatal.can->fail_type=1;
    fatal.can->fail_result=CanSendResult::Error;
    fatal.tick();
    expect(fatal.phase()==FloatPhase::Stopping && fatal.view().fault_latched,"non-transient failure stops");
}
void testM1()
{
    Fixture f;
    f.startFloat();
    f.can->temp[1]=60;
    f.tick();
    expect(f.phase()==FloatPhase::Damped,"60 C warning damp");
    f.can->temp[1]=22;
    f.can->voltage[1]=35;
    f.wait(240ms);
    expect(f.phase()==FloatPhase::Damped &&
           f.view().float_notice.find("35 V")!=std::string::npos,"high voltage warning without stop");
    f.can->voltage[1]=30;
    f.wait(240ms);
    expect(f.phase()==FloatPhase::Damped,"no auto-resume");
    Fixture stale;
    stale.startFloat();
    stale.can->skip_voltage[0]=true;
    stale.wait(1200ms);
    expect(stale.phase()==FloatPhase::Damped && stale.view().float_notice.find("온도")!=std::string::npos,
           "missing voltage after one second dampens");
}
void testX1()
{
    Fixture f;
    f.startFloat();
    FloatInputs q;
    q.quit=true;
    const auto stops=f.can->count(4);
    f.tick(20ms,q);
    f.tick(20ms,q);
    expect(f.can->count(4)==stops && f.phase()==FloatPhase::Damped,"repeat quit cannot switch off");
    f.offRequest();
    f.confirm();
    f.wait(2900ms);
    expect(f.view().stop_confirmed && f.session.readyToExit(f.now),"normal confirmed exit");
}
void testX2()
{
    Fixture f;
    f.startFloat();
    FloatInputs hangup;
    hangup.disconnected=true;
    hangup.term=f.now;
    f.tick(20ms,hangup);
    const auto stops=f.can->count(4);
    const auto since=f.now;
    f.wait(4980ms);
    FloatInputs early;
    early.term=since+4999ms;
    f.tick(19ms,early);
    expect(f.can->count(4)==stops && f.phase()==FloatPhase::Descent,"early TERM ignored");
    FloatInputs confirm;
    confirm.term=since+5000ms;
    f.tick(1ms,confirm);
    expect(f.can->count(4)==stops+3 && f.phase()==FloatPhase::Stopping,"new TERM at five seconds");
}
void testC1()
{
    auto p=std::filesystem::temp_directory_path()/"no-float-settings.yaml";
    auto locked=config::prepareFloat(p.string(),motors(),jointLimits());
    expect(!locked.available() && !locked.reasons.empty(),"missing YAML locked");
    std::string bad=(std::filesystem::temp_directory_path()/"float-c1-XXXXXX").string();
    const int fd=::mkstemp(bad.data());
    expect(fd>=0,"temporary bad YAML");
    ::close(fd);
    {
        std::ofstream out(bad);
        out<<"float_enabled: try\nhand_limits_confirmed: false\nvoltage_warning_v: 45 V\n"
            "unknown_field: true\njoints: {}\n";
    }
    locked=config::prepareFloat(bad,motors(),jointLimits());
    expect(!locked.available() && locked.reasons.size()>5 &&
           std::any_of(locked.reasons.begin(),locked.reasons.end(),[](const auto& reason){
               return reason.find("unknown_field")!=std::string::npos;
           }),"malformed or unknown settings lock and report multiple reasons");
    if(const char* path=std::getenv("RAVEN_FLOAT_EXAMPLE")) {
        locked=config::prepareFloat(path,motors(),jointLimits());
        expect(!locked.available(),"example remains locked");
        expect(std::any_of(locked.reasons.begin(),locked.reasons.end(),[](const auto& value){
            return value.find("float_enabled")!=std::string::npos;
        }),"example disabled reason recorded");
    }
}
void testC2()
{
    auto s=setup();
    s.walls[1].stiffness_nm_rad=40;
    config::validateFloatWalls(s,motors(),jointLimits());
    expect(!s.available(),"K=40 invalid with 60 ms damping bound");
}
void testL1()
{
    const auto root = std::filesystem::temp_directory_path();
    std::string blocker=(root/"raven-log-not-directory-XXXXXX").string();
    const int fd=::mkstemp(blocker.data());
    expect(fd>=0,"temporary log blocker");
    ::close(fd);
    bool failed=false;
    try { logging::ControlLog log(blocker); } catch (...) { failed=true; }
    expect(failed,"invalid log cannot start");

    struct Gate {std::atomic<bool> go{false};};
    auto gate=std::make_shared<Gate>();
    logging::ControlLog log([gate](const auto&){
        while(!gate->go.load())
            std::this_thread::sleep_for(1ms);
        return false;
    });
    const auto begin=Clock::now();
    for(unsigned i=0;i<2200;++i) log.push({});
    const auto elapsed=Clock::now()-begin;
    gate->go.store(true);
    const auto limit=Clock::now()+500ms;
    while(log.healthy() && Clock::now()<limit)
        std::this_thread::sleep_for(1ms);
    expect(log.lost()>0 && elapsed<200ms && !log.healthy(),
           "slow/failed sink drops records without blocking producer");
    Fixture cannot_start(0ms,false,false);
    cannot_start.prepare();
    expect(!cannot_start.view().float_prompt,"missing startup log locks FLOAT");
    expectNoEnable(cannot_start);

    auto fail_active=std::make_shared<std::atomic<bool>>(false);
    logging::ControlLog runtime_log([fail_active](const auto&){return !fail_active->load();});
    Fixture live(0ms,false,true,&runtime_log);
    live.startFloat();
    const auto stops=live.can->count(4);
    fail_active->store(true);
    runtime_log.push({});
    const auto active_deadline=Clock::now()+500ms;
    while(runtime_log.healthy() && Clock::now()<active_deadline)
        std::this_thread::sleep_for(1ms);
    live.tick();
    expect(live.view().log_failed && live.phase()==FloatPhase::Float && live.can->count(4)==stops,
           "runtime log failure warns without stopping active control");
}

void testW2()
{
    constexpr double step=0.001, K=33;
    for (unsigned delay : {20U, 40U, 60U}) {
        for (double inertia : {0.12, 0.35}) {
            for (double damping : {1.5, 2.97, 3.0}) {
                std::deque<double> history(delay, 0.008);
                double position=0.008, velocity=0, peak=0;
                for (unsigned i=0; i<1600; ++i) {
                    const auto delayed=history.front();
                    history.pop_front();
                    history.push_back(position);
                    // A linear contact model around an engaged wall.
                    velocity+=(-K*delayed-damping*velocity)*step/inertia;
                    position+=velocity*step;
                    peak=std::max(peak, std::abs(position));
                }
                expect(std::isfinite(peak),"finite wall simulation");
                std::cout<<"wall model delay_ms="<<delay<<" inertia_kg_m2="<<inertia
                         <<" kd="<<damping<<" peak_rad="<<peak<<"\n";
            }
        }
    }
}
void testX3()
{
    Fixture idle;
    const auto idle_before=idle.can->count(4);
    idle.session.emergencyShutdown([&](auto t){idle.now=t;});
    expect(idle.can->count(4)>=idle_before+3 && idle.view().stop_confirmed,"OFF exception stop observed");
    Fixture enabling;
    enabling.prepare();
    enabling.confirm(500ms);
    const auto enabling_time=enabling.now;
    const auto first_new=enabling.can->out.size();
    enabling.session.emergencyShutdown([&](auto t){enabling.now=t;});
    const auto& emergency=enabling.can->out.at(first_new);
    expect(type(emergency.frame)==4 && emergency.at==enabling_time,
           "exception before compensation stops within the same call");
    for (auto failure : {CanSendResult::Sent, CanSendResult::WouldBlock, CanSendResult::Error}) {
        Fixture f;
        f.startFloat();
        const auto index=f.can->out.size();
        const auto time=f.now;
        if(failure!=CanSendResult::Sent) {
            f.can->fail_type=1;
            f.can->fail_result=failure;
        }
        f.session.emergencyShutdown([&](auto t){f.now=t;});
        auto stop=std::find_if(f.can->out.begin()+index,f.can->out.end(),[](const auto& tx){
            return type(tx.frame)==4;
        });
        expect(stop!=f.can->out.end() && stop->at-time<=10s && f.view().stop_confirmed,
               "exception path reaches stop and confirmation");
        if(failure==CanSendResult::Sent)
            expect(stop->at-time==10s && f.can->kd_sent[1]==3,"bounded descent before exceptional stop");
        else
            expect(stop->at-time<=100ms,"descent write failure stops within failure threshold");
    }
}
void testG1()
{
    Fixture f;
    auto send=[&](const CanFrame& frame){return MotorSessionWireTest::send(f.session,frame);};
    for(unsigned kind=0; kind<32; ++kind) {
        CanFrame frame{(kind<<24)|(0xFD<<8)|1U,8,{}};
        if (kind==17) frame.data={0x19,0x70};
        const auto sent=send(frame);
        expect((sent==CanSendResult::Sent)==(kind==4 || kind==17),"only permitted OFF CAN types");
    }
    for (const auto malformed : {CanFrame{(4U<<24)|4U,8,{}},
                                CanFrame{(17U<<24)|(0xFD<<8)|1U,0,{}},
                                CanFrame{(17U<<24)|(0xFD<<8)|1U,8,{0x02,0x70}}})
        expect(send(malformed)==CanSendResult::Rejected,"bad CAN ID/DLC/index blocked");
    f.startFloat();
    const auto current=std::find_if(f.can->out.rbegin(),f.can->out.rend(),[](const auto& tx){
        return type(tx.frame)==1;
    })->frame;
    for (unsigned corrupt : {0U,1U,2U,3U,4U}) {
        auto unsafe=current;
        if(corrupt==0) put(unsafe,4,100);
        if(corrupt==1) put(unsafe,2,0);
        if(corrupt==2) put(unsafe,6,65000);
        if(corrupt==3) put(unsafe,0,0);
        if(corrupt==4) unsafe.id=(unsafe.id&0xFF0000FF)|0xFFFF00;
        expect(send(unsafe)==CanSendResult::Rejected,"unsafe MIT rejected");
    }
    const auto stops=f.can->count(4);
    f.tick();
    expect(f.view().fault_latched && f.can->count(4)==stops+3,
           "rejection while powered triggers immediate three-axis stop");
}
void testG2()
{
    Fixture f;
    auto send=[&](const CanFrame& frame){return MotorSessionWireTest::send(f.session,frame);};
    CanFrame enable{(3U<<24)|(0xFD<<8)|1U,8,{}};
    expect(send(enable)==CanSendResult::Rejected,"no confirmed Type 3 route");
    f.startFloat();
    expect(send(enable)==CanSendResult::Rejected,"no duplicate enable while running");
    f.can->q[1]=1.04;
    f.tick();
    const auto got=std::find_if(f.can->out.rbegin(),f.can->out.rend(),[](const auto& tx){
        return type(tx.frame)==1 && target(tx.frame)==2;
    })->frame;
    auto increase=got;
    increase.id=(increase.id&0xFF0000FF)|
        (static_cast<std::uint32_t>(hal::encodeRs02Torque(torque(got)+0.5))<<8);
    expect(send(increase)==CanSendResult::Rejected,"cannot increase descent torque");
}
void testPositionStartupAndExit()
{
    Fixture f(0ms, false, true, nullptr, true);
    FloatInputs request;
    request.request_position = true;
    f.tick(20ms, request);
    for (unsigned i = 0; i < 80 && !f.view().float_prompt; ++i)
        f.tick();
    expect(f.view().float_prompt.has_value(), "position preparation needs an operator confirmation");
    expect(f.can->count(3) == 0, "position does not power without confirmation");
    f.confirm(500ms);
    expect(f.phase() == FloatPhase::Enabling && f.can->count(3) == 3,
           "position uses the zero-output enable handshake");
    f.wait(2700ms);
    expect(f.phase() == FloatPhase::Position &&
           f.view().float_notice == "POSITION · HOLD", "position enters HOLD after all ramps");
    expect(std::abs(f.can->kd_sent[2] - 2.5) <= 5.0 / 65535 &&
           std::abs(f.can->torque_sent[1] - 1.49) < 0.002,
           "position HOLD sends configured damping and gravity");
    f.offRequest();
    f.confirm();
    f.wait(4200ms);
    expect(f.phase() == FloatPhase::Off && f.view().stop_confirmed,
           "stationary synthetic support test leads to OFF");
}

void testPositionWireBoundary()
{
    using Result = MotorSessionWireTest::PositionSend;
    Fixture f(0ms, false, true, nullptr, true);
    std::array<control::PositionWirePermit, 3> batch{};
    for (std::size_t i = 0; i < batch.size(); ++i) {
        const auto& axis = f.position_setup.limits.axes[i];
        batch[i].expected = {0, 0, axis.kp_nm_rad, axis.kd_nm_s_rad, 0.1};
        batch[i].fresh_q_rad = 0.0;
        batch[i].stationary = true;
    }

    auto start = f.can->count(1);
    expect(MotorSessionWireTest::sendPosition(f.session, batch, f.now) == Result::Stop &&
           f.can->count(1) == start, "POSITION MIT requires a Run handshake");
    f.startFloat();
    start = f.can->count(1);
    expect(MotorSessionWireTest::sendPosition(f.session, batch, f.now) == Result::Complete &&
           f.can->count(1) == start+3, "authorized stationary POSITION reaches all axes");
    for (std::size_t i = 0; i < batch.size(); ++i) {
        const auto& frame = f.can->out[f.can->out.size()-3+i].frame;
        expect((frame.id & 255U) == i+1 && word(frame,4) != 0,
               "POSITION transmits actual Kp to the expected motor");
    }

    f.can->fail_type = 1;
    f.can->fail_axis = 2;
    start = f.can->count(1);
    expect(MotorSessionWireTest::sendPosition(f.session, batch, f.now) == Result::Interrupted &&
           f.can->count(1) == start+2, "partial write interrupts the batch before axis three");
    expect(MotorSessionWireTest::sendPosition(f.session, batch, f.now) == Result::Interrupted &&
           MotorSessionWireTest::sendPosition(f.session, batch, f.now) == Result::Stop,
           "three blocked cycles require STOP");

    start = f.can->count(1);
    batch[2].expected.kd_nm_s_rad = 3.0;
    expect(MotorSessionWireTest::sendPosition(f.session, batch, f.now) == Result::Descend &&
           f.can->count(1) == start, "reject invalid HOLD Kd before any frame and require descent");
}

void testG3()
{
    Fixture f;
    auto send=[&](const CanFrame& frame){return MotorSessionWireTest::send(f.session,frame);};
    const unsigned id=(4U<<24)|(0xFD<<8)|1U;
    for (const auto stop : {CanFrame{id,8,{}},CanFrame{id,0,{}},CanFrame{id,8,{1}}}) {
        expect(send(stop)==CanSendResult::Sent,"known motor stop not dropped due to format");
        const auto& transmitted=f.can->out.back().frame;
        expect(transmitted.dlc==8 && zeroBytes(transmitted),"stop normalized to all zero bytes");
    }
    expect(f.view().corrected_stop_frame,"malformed stop corrections reported");
    MotorSessionWireTest::enable(f.session);
    expect(send({(3U<<24)|(0xFD<<8)|1U,0,{}})==CanSendResult::Rejected,"reject noncanonical enable");
    expect(send({(3U<<24)|(0xFD<<8)|1U,8,{}})==CanSendResult::Sent,"canonical enable once");
    expect(send({(3U<<24)|(0xFD<<8)|1U,8,{}})==CanSendResult::Rejected,"same ID cannot re-enable");

    class Legacy final : public hal::CanTransport {
    public:
        bool send(const CanFrame& frame) override { frames.push_back(frame); return true; }
        CanReceiveResult receive(CanFrame&,std::chrono::milliseconds) override
        { return CanReceiveResult::Timeout; }
        std::vector<CanFrame> frames;
    } legacy;
    std::vector<hal::JointMotorConfig> map{{joint_names[0],1}};
    hal::MotorDriver driver(legacy,std::move(map),jointLimits());
    expect(driver.stopAll() && legacy.frames.size()==1 && legacy.frames.front().dlc==0,
           "legacy power frame format untouched");
}

FloatInputs inputWith(bool FloatInputs::* event)
{
    FloatInputs input;
    input.*event=true;
    return input;
}

void testF3()
{
    for (double pose : {-0.6, -0.25, 0.33}) {
        for (unsigned interrupt=0; interrupt<7; ++interrupt) {
            Fixture f;
            f.startFloat();
            f.can->q[1]=pose;
            f.wait(360ms);
            f.tick(20ms, inputWith(&FloatInputs::stop));
            f.wait(320ms);
            const auto stops=f.can->count(4);
            f.tick(20ms, inputWith(&FloatInputs::request_float));
            f.confirm();
            f.wait(40ms);
            const auto full_torque=1.49-std::copysign(0.5,pose);
            expect(f.phase()!=FloatPhase::Descent && f.can->count(4)==stops &&
                   f.view().float_alpha==1 && std::abs(f.can->torque_sent[1]-full_torque)<0.001,
                   "resume never compares startup angle");
            switch (interrupt) {
            case 0: f.wait(320ms); break;
            case 1: f.tick(20ms, inputWith(&FloatInputs::stop)); break;
            case 2: f.tick(20ms, inputWith(&FloatInputs::quit)); break;
            case 3: f.tick(61ms); break;
            case 4: f.can->temp[1]=60; f.tick(); break;
            case 5: f.can->voltage[1]=35; f.wait(240ms); break;
            case 6: f.can->quiet[1]=true; f.wait(280ms); break;
            }
            if (interrupt == 6)
                expect(f.phase()==FloatPhase::Descent,"lost feedback during resume descends");
            else
                expect(f.phase()==(interrupt ? FloatPhase::Damped : FloatPhase::Float) &&
                       f.can->count(4)==stops && f.view().float_alpha==1 &&
                       std::abs(f.can->torque_sent[1]-full_torque)<0.001,
                       "resume keeps full compensation");
        }
    }
}

void testE7()
{
    for (bool releasing : {false,true}) {
        for (bool wall : {false,true}) {
            Fixture f;
            if (!wall) {
                f.config.walls[1].min_rad=-0.2;
                f.config.walls[1].max_rad=0.2;
            }
            f.can->q[1]=wall ? 0.9*radians_per_degree : 2*radians_per_degree;
            f.prepare();
            f.confirm(500ms);
            f.wait(releasing ? 600ms : 360ms);
            f.can->q[1]=(wall ? 2.6 : 3.5)*radians_per_degree;
            f.tick();
            expect(f.phase()==FloatPhase::Descent,"startup aborts on wall or outside +/-3 deg");
        }
    }
}

void testE7Wall()
{
    Fixture support;
    support.startFloat();
    support.can->q[1]=0.9*radians_per_degree;
    support.wait(360ms);
    const auto kd_before=support.can->kd_sent[1];
    support.offRequest();
    support.confirm();
    std::cout<<"P2-E7 approach Kd before="<<kd_before<<" after="<<support.can->kd_sent[1]<<'\n';
    expect(kd_before>2.5 && std::abs(support.can->kd_sent[1]-kd_before)<1e-5,
           "wall approach damping maintained entering support check");
    support.wait(480ms);
    support.can->q[1]=2.6*radians_per_degree;
    support.tick();
    expect(support.phase()==FloatPhase::Restore,"entering wall aborts support test");
    support.wait(240ms);
    expect(std::abs(support.can->torque_sent[1]-1.49)<0.001,
           "wall cannot rearm inside after support abort");
    support.can->q[1]=0;
    support.tick(20ms, {}, false);
    expect(std::abs(support.can->torque_sent[1]-1.49)<0.001,
           "old feedback cannot rearm wall");
    support.tick();
    support.can->q[1]=2.6*radians_per_degree;
    support.tick();
    expect(support.can->torque_sent[1]<1.1,"new outside feedback rearms wall");
}

void testE8()
{
    for (unsigned interrupt=0; interrupt<5; ++interrupt) {
        Fixture f;
        f.prepare();
        f.confirm(500ms);
        f.wait(360ms);
        const auto count=f.can->count(4);
        if (interrupt==0) {
            f.can->fail_type=1;
            f.can->fail_axis=2;
        }
        if (interrupt==1) f.model().values[1]=4;
        if (interrupt==4) {
            f.wait(560ms);
            f.offRequest();
            f.confirm();
            f.wait(500ms);
            f.can->q[1]=0.026;
            f.tick();
            expect(f.phase()==FloatPhase::Restore,"support check failed and is restoring");
            f.can->fail_type=1;
            f.can->fail_axis=2;
        }
        FloatInputs input;
        input.stop=interrupt==2;
        f.tick(interrupt==3 ? 61ms : 20ms, input);
        f.can->fail_type=0;
        expect(f.phase()!=FloatPhase::Damped && f.can->count(4)==count,
               "interrupted partial compensation is not Damped FLOAT");
        f.can->q[1]=0.055;
        f.tick();
        if (interrupt==4)
            expect(f.phase()==FloatPhase::Restore && f.can->count(4)==count,
                   "Restore continues despite transient blockage or unconfirmed support");
        else
            expect(f.phase()==FloatPhase::Descent && f.can->count(4)==count,
                   "unconfirmed support during partial interruption descends immediately");
    }
    Fixture permitted;
    permitted.prepare();
    permitted.confirm(500ms);
    permitted.wait(360ms);
    permitted.tick(20ms, inputWith(&FloatInputs::stop));
    expect(permitted.phase()!=FloatPhase::Damped && permitted.phase()!=FloatPhase::Descent,
           "confirmed supported partial interruption has its own state");
    permitted.tick(20ms, inputWith(&FloatInputs::request_float));
    expect(!permitted.view().float_prompt ||
           permitted.view().float_prompt->kind!=FloatPromptKind::Resume,
           "partial compensation cannot resume directly");
    permitted.offRequest();
    permitted.confirm();
    permitted.wait(2900ms);
    expect(permitted.phase()==FloatPhase::Off && permitted.view().stop_confirmed,
           "new support confirmation permits normal shutdown");
}

void testC3()
{
    const auto* urdf=std::getenv("RAVEN_P2_TEST_URDF");
    if (!urdf) {
        std::cout<<"P2-C3: real URDF tests only with Pinocchio ON\n";
        return;
    }
    auto cfg=motors();
    cfg.gravity_compensation.urdf_path=urdf;
    cfg.gravity_compensation.max_joint_torque_nm={0.2,2.2,0.2};
    std::string path=(std::filesystem::temp_directory_path()/"raven-p2-c3-XXXXXX").string();
    const int fd=::mkstemp(path.data());
    expect(fd>=0,"temporary synthetic FLOAT settings");
    ::close(fd);
    {
        std::ofstream out(path);
        out<<"float_enabled: true\nhand_limits_confirmed: true\nvoltage_warning_v: 32\n"
             "temperature_warning_c: 60\noverspeed_rad_s: 1.5\n"
             "log_directory: /tmp\njoints:\n";
        for (const auto* joint : joint_names)
            out<<"  "<<joint<<": {wall_min_rad: -0.05, wall_max_rad: 0.05,"
                 " wall_k_nm_rad: 20, wall_max_torque_nm: 0.5, wall_kd_nm_s_rad: 1.8}\n";
    }
    unsigned completed=0;
    for (bool mac : {false,true}) {
        const JointVector low=mac ? JointVector{-3.14,-3.14,-1.0} : JointVector{-3.14,-3.4,-0.1};
        const JointVector high=mac ? JointVector{3.14,1.0,3.14} : JointVector{3.14,0.1,3.4};
        safety::JointLimiterMap limits;
        for (std::size_t i=0; i<low.size(); ++i) {
            safety::JointLimitConfig joint;
            joint.joint_name=joint_names[i];
            joint.hard_min_rad=low[i];
            joint.hard_max_rad=high[i];
            joint.soft_margin_rad=0.03;
            joint.confirmed=true;
            limits.emplace(joint.joint_name, safety::JointLimiter(joint));
        }
        for (double scale : {1.0,1.1}) {
            cfg.gravity_compensation.scale=scale;
            const auto start=Clock::now();
            auto verified=config::prepareFloat(path,cfg,limits);
            const auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-start).count();
            std::cout<<"P2-C3 "<<(mac ? "Mac" : "8/29")<<" scale="<<scale<<" ms="<<ms
                     <<" ready="<<verified.available()<<'\n';
            for (const auto& reason : verified.reasons)
                std::cout<<"  "<<reason<<'\n';
            const bool computed=std::all_of(verified.reasons.begin(),verified.reasons.end(),[](const auto& reason){
                return reason.find("gravity range plus 5% exceeds limit")!=std::string::npos;
            });
            completed+=computed && (mac || verified.available());
        }
        if (mac) {
            cfg.gravity_compensation.max_joint_torque_nm[1]=0.4;
            const auto below=config::prepareFloat(path,cfg,limits);
            expect(!below.available() &&
                   std::any_of(below.reasons.begin(),below.reasons.end(),[](const auto& reason){
                       return reason.find("gravity range plus 5% exceeds limit")!=std::string::npos;
                   }),"insufficient gravity allowance refused");
        }
    }
    expect(completed==4,"both real ranges finish conservative gravity verification");
}

void testL2()
{
    for (bool blocked : {false,true}) {
        struct Writer {std::atomic<bool> entered{false}, release{false}, final_saved{false};};
        const auto writer=std::make_shared<Writer>();
        auto log=std::make_unique<logging::ControlLog>([writer,blocked](const auto& sample) {
            if (sample.phase!=255)
                return true;
            writer->entered=true;
            if (blocked) {
                while (!writer->release)
                    std::this_thread::sleep_for(1ms);
            } else {
                std::this_thread::sleep_for(20ms);
            }
            writer->final_saved=true;
            return true;
        });
        Fixture f(0ms,false,true,log.get());
        f.startFloat();
        f.can->fault[0]=1;
        const auto stops=f.can->count(4);
        f.tick();
        expect(f.can->count(4)==stops+3,"fault sends all stops before logging shutdown");
        f.tick(20ms, inputWith(&FloatInputs::quit));
        for (unsigned n=0; n<25 && !f.session.readyToExit(f.now); ++n)
            f.tick();
        expect(f.session.readyToExit(f.now),"stop or confirmation deadline precedes logging shutdown");
        logging::ControlSample marker;
        marker.phase=255;
        log->push(marker);
        const auto start=Clock::now();
        const auto lost=log->finish();
        const auto elapsed=Clock::now()-start;
        writer->release=true;
        expect(elapsed<150ms,"logging shutdown bounded at 100 ms with scheduler allowance");
        if (blocked)
            expect(lost>=1 && writer->entered,"blocked final write reported missing");
        else
            expect(lost==0 && writer->final_saved,"normal last record saved before exiting");
    }
}

void testRandom(std::uint32_t seed)
{
    for (unsigned run=0;run<8;++run) {
        std::mt19937 rng(seed+run);
        Fixture f;
        if (run<4) {
            f.prepare();
            f.confirm(500ms);
            f.wait(std::chrono::milliseconds{220+20*(rng()%12)});
        } else {
            f.startFloat();
        }
        for(unsigned cycle=0;cycle<100;++cycle) {
            FloatInputs req;
            const unsigned choice=rng()%16;
            req.stop=choice==0;
            req.request_off=choice==1;
            req.request_float=choice==2;
            req.confirm=choice==3;
            if(choice==4) f.can->q[1]=0.02;
            if(choice==5) f.can->q[1]=0;
            if(choice==6) f.can->quiet[1]=true;
            if(choice==7) f.can->quiet[1]=false;
            f.can->receive_error=choice==8 && cycle>=7;
            f.can->fail_type=choice==9 ? 1 : 0;
            f.can->fail_axis=2;
            f.model().values[1]=choice==10 ? 4 : 1.49;
            if(req.confirm && f.view().float_prompt)
                f.session.modes().armFloatPrompt(f.view().float_prompt->id,f.now);
            try {
                f.tick(choice==11 ? 61ms : 20ms,req);
                expect(f.can->count(3)==3,"random operations cannot re-enable motors");
                expect(f.phase()!=FloatPhase::Damped || f.view().float_alpha==1,
                       "every randomized Damped FLOAT cycle has full alpha");
            } catch (...) {
                std::cerr<<"seed="<<seed+run<<" cycle="<<cycle<<"\n";
                throw;
            }
        }
    }
}

}  // namespace

int main(int argc, char** argv)
{
    if (argc==3 && (std::string_view{argv[1]}=="--trace-supervised" || std::string_view{argv[1]}=="--trace" ||
                    std::string_view{argv[1]}=="--trace-scenarios")) {
        comparison_supervised=std::string_view{argv[1]}=="--trace-supervised";
        const bool named = comparison_supervised || std::string_view{argv[1]}=="--trace-scenarios";
        std::ofstream out(argv[2], std::ios::binary);
        if (!out)
            return 1;
        comparison_trace=&out;
        try {
            const std::pair<const char*,void(*)()> scenarios[] = {
                {"E2",testE2}, {"E3",testE3}, {"E4",testE4}, {"E6",testE6},
                {"F1",testF1}, {"F2",testF2}, {"F3",testF3}, {"E7",testE7},
                {"E7Wall",testE7Wall}, {"E8",testE8}, {"Wall",testWall}, {"O1",testO1},
                {"O2",testO2}, {"O3",testO3}, {"S1",testS1}, {"S2",testS2},
                {"D1",testD1}, {"D2",testD2}, {"D3",testD3}, {"FaultWhileTransitioning",testFaultWhileTransitioning},
                {"T1",testT1}, {"T2T3",testT2T3}, {"N1",testN1}, {"M1",testM1},
                {"X1",testX1}, {"X2",testX2}, {"X3",testX3}, {"G1",testG1},
                {"G2",testG2}, {"G3",testG3},
            };
            for (const auto& [name, scenario] : scenarios) {
                if (named) out<<"scenario "<<name<<'\n';
                scenario();
            }
            if (named) out<<"scenario random\n";
            testRandom(0x521122);
        } catch (const std::exception& error) {
            std::cerr<<"P2-A1 trace failed: "<<error.what()<<'\n';
            return 1;
        }
        out.flush();
        return out ? 0 : 1;
    }

    const std::pair<const char*,void(*)()> tests[] = {
        {"P2-C1", testC1}, {"P2-C2", testC2}, {"P2-E1",testE1}, {"P2-E2",testE2},
        {"P2-E3",testE3}, {"P2-E4",testE4}, {"P2-E5",testE5}, {"P2-E6",testE6},
        {"P2-F1",testF1}, {"P2-F2",testF2}, {"P2-W1",testWall}, {"P2-W2",testW2},
        {"P2-O1",testO1}, {"P2-O2",testO2}, {"P2-O3",testO3}, {"P2-O4",testO4}, {"P2-S1",testS1},
        {"P2-S2",testS2}, {"P2-D1",testD1}, {"P2-D2",testD2}, {"P2-D3",testD3},
        {"P2-D3 transitions",testFaultWhileTransitioning},
        {"P2-T1",testT1}, {"P2-T2/T3",testT2T3}, {"P2-N1",testN1}, {"P2-M1",testM1},
        {"P2-X1",testX1}, {"P2-X2",testX2}, {"P2-X3",testX3},
        {"P2-F3",testF3}, {"P2-E7",testE7}, {"P2-E7 wall",testE7Wall}, {"P2-E8",testE8}, {"P2-C3",testC3}, {"P2-L2",testL2},
        {"P2-G1",testG1}, {"P2-G2",testG2}, {"P2-G3",testG3}, {"P2-L1",testL1},
        {"P3-W1 batch",testPositionWireBoundary},
        {"P3-E1 startup and supported exit",testPositionStartupAndExit}
    };
    bool failed=false;
    for(auto [id,test]:tests) {
        try { test(); std::cout<<id<<" PASS\n"; }
        catch(const std::exception& error) { failed=true; std::cerr<<id<<" FAIL: "<<error.what()<<'\n'; }
    }
    constexpr std::uint32_t seed=0x521122;
    try {testRandom(seed); std::cout<<"P2 random seeds "<<seed<<"-"<<seed+7<<" PASS\n";}
    catch(const std::exception& error) {failed=true; std::cerr<<"P2 random FAIL: "<<error.what()<<'\n';}
    return failed ? 1 : 0;
}
