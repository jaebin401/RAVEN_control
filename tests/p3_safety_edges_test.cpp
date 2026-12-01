#define RAVEN_P3_FIXTURE_ONLY
#include "p3_session_test.cpp"
#undef RAVEN_P3_FIXTURE_ONLY
namespace {
void lastZeroMovement()
{
    for(unsigned axis=0;axis<3;++axis)for(double sign:{-1.0,1.0}) {
        Fixture f(0ms,false,true,nullptr,true);startPosition(f);f.offRequest();f.confirm();f.wait(2600ms);
        bool zero=false;
        for(unsigned n=0;n<100 && !zero;++n) {
            f.tick();for(auto it=f.can->out.rbegin();it!=f.can->out.rend() && it->at==f.now;++it)
                zero |= type(it->frame)==1 && word(it->frame,4)==0 && word(it->frame,6)==0;
        }
        expect(zero,"OffZero reached");f.can->q[axis]=sign*2.05*radians_per_degree;f.tick();f.wait(350ms);
        expect(f.can->powered[axis] && f.view().float_phase==FloatPhase::Position,"H-1 final zero movement Restore");
    }
}
void delayedRestore()
{
    Fixture f(0ms,false,true,nullptr,true);startPosition(f);f.offRequest();f.confirm();f.wait(1000ms);
    f.can->q[1]=.7*radians_per_degree;f.tick();
    const auto before=f.can->torque_sent[1];f.tick(260ms);expect(f.can->torque_sent[1]==before,"250ms freeze");
    f.tick();expect(f.can->torque_sent[1]==before,"fresh sample one cannot resume Restore");
    f.tick();expect(f.can->torque_sent[1]==before,"fresh sample two cannot resume Restore");
    f.tick();expect(f.can->torque_sent[1]>before,"fresh sample three resumes Restore");
    f.can->fail_type=1;f.can->fail_axis=2;f.tick();
    expect(f.view().position_step==static_cast<unsigned>(control::PositionRampPhase::Restore),"partial restore cannot finish");
    f.can->fail_type=0;f.wait(300ms);
    expect(f.view().position_step==static_cast<unsigned>(control::PositionRampPhase::Hold),"Restore completes after full batch");
    for(unsigned axis=0;axis<3;++axis) {
        const auto& limit=f.position_setup.limits.axes[axis];
        expect(std::abs(f.can->kd_sent[axis]-limit.kd_nm_s_rad)<=5.0/65535,"actual configured Kd on every axis");
    }
}
void unlockAndDisconnect()
{
    Fixture f(0ms,false,true,nullptr,true);startPosition(f);f.can->q[0]=2.8*radians_per_degree;f.wait(450ms);
    expect(f.view().position_locked,"tracking locks");
    f.offRequest();expect(!f.view().float_prompt,"locked OFF refusal");
    FloatInputs three;three.request_position=true;three.confirm=true;f.tick(20ms,three);
    expect(f.view().position_locked,"pre-display Y cannot unlock");f.confirm();
    expect(!f.view().position_locked,"fresh 3/Y unlock after stable error below one degree");
    FloatInputs lost;lost.disconnected=true;f.tick(20ms,lost);f.wait(4900ms);
    FloatInputs term;term.term=f.now;f.tick(20ms,term);expect(f.can->powered[0],"SIGTERM before five seconds holds");
    f.wait(120ms);term.term=f.now;f.tick(20ms,term);f.wait(40ms);
    expect(f.view().stop_confirmed,"new SIGTERM after five seconds stops with support acknowledgement");
}
void exitExpiryAndReservations()
{
    Fixture f(0ms,false,true,nullptr,true);startPosition(f);
    FloatInputs quit;quit.quit=true;f.tick(20ms,quit);expect(bool(f.view().float_prompt),"Q prompts at home");
    const auto prompt=f.view().float_prompt;f.session.modes().armFloatPrompt(prompt->id,f.now);f.wait(5100ms);
    expect(!f.view().float_prompt && f.can->powered[0],"expiry cannot power off or automatically reopen");
    f.tick(20ms,quit);expect(bool(f.view().float_prompt),"new Q renews support prompt");
    f.confirm();f.wait(500ms);f.can->q[1]=.7*radians_per_degree;f.tick();
    FloatInputs stop;stop.stop=true;f.tick(20ms,stop);f.wait(400ms);
    expect(f.can->powered[0] && f.view().float_prompt,"Q survives Restore and STOP");
}
void reentry()
{
    Fixture f(0ms,false,true,nullptr,true);f.startFloat();
    for(unsigned pass=0;pass<2;++pass) {
        FloatInputs three;three.request_position=true;f.tick(20ms,three);f.confirm(500ms);f.wait(1400ms);
        expect(f.view().float_phase==FloatPhase::Position,"FLOAT to POSITION");
        FloatInputs two;two.request_float=true;f.tick(20ms,two);f.confirm();f.wait(1400ms);
        expect(f.view().float_phase==FloatPhase::Float,"POSITION to FLOAT");
        f.wait(360ms);
    }
    FloatInputs three;three.request_position=true;f.tick(20ms,three);f.confirm(500ms);f.wait(100ms);
    FloatInputs quit;quit.quit=true;f.tick(20ms,quit);f.wait(300ms);
    expect(f.view().float_phase==FloatPhase::Damped && f.view().exit_requested,
        "quit during FLOAT entry abort remains pending in damped FLOAT");
}
void modelAndGravity()
{
    Fixture f(0ms,false,true,nullptr,true);
    FloatInputs three;three.request_position=true;f.tick(20ms,three);
    for(unsigned n=0;n<80 && !f.view().float_prompt;++n)f.tick();f.confirm(500ms);
    f.model().throws=true;f.tick();f.tick();f.wait(100ms);
    expect(f.view().float_phase==FloatPhase::Off || f.view().float_phase==FloatPhase::Stopping,"alpha-zero model failure stops directly");
    Fixture g(0ms,false,true,nullptr,true);startPosition(g);g.model().values[1]=3.0;g.tick();
    expect(g.can->powered[1] && g.view().float_notice.find("중력 한도")!=std::string::npos,"gravity limit supports and warns");
    expect(std::abs(g.can->torque_sent[1])<=2.2,"clamped gravity wire limit");
}
void trackingDuringRestore()
{
    Fixture f(0ms,false,true,nullptr,true);startPosition(f);f.offRequest();f.confirm();f.wait(2850ms);
    f.can->q[0]=2.1*radians_per_degree;f.tick();
    f.can->q[0]=4.9*radians_per_degree;f.tick();f.tick();f.tick();
    expect(f.view().position_locked,"P3-F2 tracking still trips while Restore gains are partial");
}

void mixedFreshness()
{
    Fixture f(0ms,false,true,nullptr,true);startPosition(f);
    f.can->quiet[1]=true;f.wait(80ms);f.can->q[0]=7.6*radians_per_degree;f.tick();
    const auto goal=lastTarget(f,0);
    expect(std::abs(goal-f.can->q[0])<=3*radians_per_degree,
        "P3-F2 fresh axis still enforces e_cap while another axis is stale");
    expect(f.view().position_locked,"mixed-freshness tracking anomaly locks HOLD");
}

void invalidPermit()
{
    Fixture f(0ms,false,true,nullptr,true);const auto axis=f.position_setup.limits.axes[1];
    control::PositionWirePermit permit;permit.fresh_q_rad=0;permit.stationary=true;
    permit.expected={0,0,axis.kp_nm_rad,axis.kd_nm_s_rad,0};
    expect(bool(control::preparePositionFrame(axis,permit)),"valid HOLD permit");
    permit.expected.kp_nm_rad-=500.0/65535;
    expect(!control::preparePositionFrame(axis,permit),"configured Kp required in HOLD, even if permit itself requests invalid gain");
    permit.phase=control::PositionRampPhase::OffStiffness;permit.phase_start_kp=10;
    permit.expected.kp_nm_rad=10+500.0/65535;
    expect(!control::preparePositionFrame(axis,permit),"gain phase must stay between actual start and goal");
}
}
int main()
{
    const std::pair<const char*,void(*)()> tests[]={{"H-1 final zero",lastZeroMovement},{"P3-F1 Restore recovery",delayedRestore},
        {"P3-F2/Q1 unlock and EOF",unlockAndDisconnect},{"P3-Q1 expiry/Restore",exitExpiryAndReservations},
        {"P3-T1 reentry",reentry},{"P3-E1/F1 model/gravity",modelAndGravity},{"P3-W1 permit gain bounds",invalidPermit},{"P3-F2 mixed freshness",mixedFreshness},{"P3-F2 partial Restore tracking",trackingDuringRestore}};
    bool failed=false;for(auto [name,test]:tests)try{test();std::cout<<name<<" PASS\n";}
        catch(const std::exception& e){failed=true;std::cerr<<name<<" FAIL: "<<e.what()<<'\n';}
    return failed ? 1 : 0;
}
