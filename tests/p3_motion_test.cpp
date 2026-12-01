#define main p2_fixture_main
#include "p2_float_test.cpp"
#undef main

namespace {
struct MovingFixture {
    config::FloatSetup floating=setup();
    logging::ControlLog log{[](const auto&){return true;}};
    Clock::time_point now{2s};
    config::PositionSetup position=positionFixture(floating,true);
    safety::JointLimiterMap limits;
    std::unique_ptr<MotorSession> session;
    MockCan* can=nullptr;
    bool follow=true;
    MovingFixture(bool float_locked=false) {
        const JointVector low{-3.14,-3.4,-.1},high{3.14,.1,3.4},margin{.174533,.03,.03};
        for(std::size_t i=0;i<3;++i) {
            safety::JointLimitConfig c;c.joint_name=joint_names[i];c.hard_min_rad=low[i];
            c.hard_max_rad=high[i];c.soft_margin_rad=margin[i];c.confirmed=true;
            limits.emplace(c.joint_name,safety::JointLimiter(c));
            position.limits.axes[i].soft_min_rad=low[i]+margin[i];
            position.limits.axes[i].soft_max_rad=high[i]-margin[i];
        }
        position.motion_enabled=position.script_enabled=position.teach_enabled=true;position.identity=1234;
        position.showcase_count=5;
        const JointVector degrees[]={{0,-30,0},{25,-45,30},{-25,-45,30},{0,-55,60},{0,-30,0}};
        for(std::size_t n=0;n<5;++n)for(std::size_t i=0;i<3;++i)position.showcase[n][i]=degrees[n][i]*radians_per_degree;
        if(float_locked)floating.reasons.push_back("test lock");
        session=std::make_unique<MotorSession>(motors(),limits,[this]{return now;},
            float_locked ? nullptr : &floating,&log,&position);
        auto fake=std::make_unique<MockCan>(now);can=fake.get();can->position_wire_test=true;
        session->start(std::move(fake),now);tick();
    }
    RobotState view() const{return session->state(now);}
    void tick(Clock::duration step=20ms,FloatInputs input={},bool samples=true) {
        now+=step;session->modes().beforePoll(*session,now);if(samples)can->sample();session->poll();
        auto plan=session->modes().planFloat(*session,input,now);
        if(!plan.float_owned)plan.off=OffRequests{input.stop,false,input.quit||input.disconnected||bool(input.term)};
        switch(plan.stage) {
        case Stage::Off:session->runOff(plan,now);break;
        case Stage::Enabling:session->enableOrSendZero(plan.activate,now);break;
        case Stage::Position:session->runPosition(now);break;
        case Stage::Float:session->runFloat(plan.commands,now);break;
        case Stage::SafeDescent:session->sendDescent(now);break;
        case Stage::Stopping:session->runStopping(plan,now);break;
        }
        session->modes().finishCycle(*session,plan,now);
        expect(view().jog_remaining_rad<=3*radians_per_degree+1e-12,"P3-J1 remaining distance never exceeds three degrees");
        if(follow)for(auto it=can->out.rbegin();it!=can->out.rend() && it->at==now;++it) {
            if(type(it->frame)==1 && it->result==CanSendResult::Sent && word(it->frame,4)>0)
                can->q[target(it->frame)-1]=(word(it->frame,0)/32767.5-1)*720*radians_per_degree;
        }
    }
    void wait(unsigned cycles){for(unsigned n=0;n<cycles;++n)tick();}
    void settleWorker(){for(unsigned n=0;n<8;++n){std::this_thread::sleep_for(1ms);tick();}}
    void request(int key){FloatInputs in;in.position_request=key;in.request_off=key==1;in.request_float=key==2;
        in.request_position=key==3;tick(20ms,in);}
    void confirm(bool enabling=false) {
        const auto prompt=view().float_prompt;expect(bool(prompt),"prompt required");
        session->modes().armFloatPrompt(prompt->id,now);if(enabling)wait(25);
        FloatInputs y;y.confirm=true;tick(20ms,y);
    }
    void start() {
        request(3);for(unsigned n=0;n<80 && !view().float_prompt;++n)tick();confirm(true);wait(130);
        expect(view().float_phase==FloatPhase::Position,"POSITION startup");
    }
};
[[maybe_unused]] void pathTests()
{
    MovingFixture f;auto& p=f.position;
    safety::PathRequest req;req.from={};req.kind=safety::PathKind::Script;req.points=p.showcase;req.count=5;
    const auto checked=safety::PathChecker::check(*p.stand,p.limits,req);
    expect(!checked.error && checked.count>=5,"P3-G2 showcase incl lift and every home path");
    req.from={60*radians_per_degree,-5*radians_per_degree,20*radians_per_degree};
    req.kind=safety::PathKind::Playback;req.count=1;req.points[0]={-60*radians_per_degree,-5*radians_per_degree,20*radians_per_degree};
    expect(safety::PathChecker::check(*p.stand,p.limits,req).error,"P3-G2 dangerous middle rejected");
    req.kind=safety::PathKind::Home;
    for(auto q: {JointVector{40,-10,30},JointVector{25,-45,30}}) {
        for(auto& x:q)x*=radians_per_degree;req.from=q;
        const auto home=safety::PathChecker::check(*p.stand,p.limits,req);
        expect(!home.error && home.count>=3,"P3-H1 full home route");
        expect(home.legs[home.count-1].speed[1]<=.08 && home.legs[home.count-1].contact,"slow final approach");
    }
    req.from={0,-170*radians_per_degree,30*radians_per_degree};
    expect(safety::PathChecker::check(*p.stand,p.limits,req).error,"table violation rejected");
    std::atomic<std::uint64_t> generation{2};req.from={};
    expect(safety::PathChecker::check(*p.stand,p.limits,req,&generation,1).error ||
        safety::PathChecker::check(*p.stand,p.limits,req,&generation,1).count==0,"cancelled route not usable");
}
[[maybe_unused]] void scriptStop()
{
    MovingFixture f;f.start();f.request(4);f.confirm();f.settleWorker();
    f.wait(50);const auto before=f.can->q;FloatInputs stop;stop.stop=true;f.tick(20ms,stop);f.wait(20);
    const auto after=f.can->q;f.wait(50);
    for(std::size_t i=0;i<3;++i)expect(std::abs(after[i]-before[i])<=3.52*radians_per_degree,"P3-S1 extra travel");
    expect(f.can->q==after,"STOP must not resume automatically");
    expect(f.view().float_phase==FloatPhase::Position && f.can->powered[0],"STOP keeps POSITION power");
}
[[maybe_unused]] void scriptHomeOff()
{
    MovingFixture f;f.start();f.request(4);f.confirm();f.settleWorker();
    safety::PathRequest request;request.kind=safety::PathKind::Script;request.from={};
    request.points=f.position.showcase;request.count=f.position.showcase_count;
    const auto path=safety::PathChecker::check(*f.position.stand,f.position.limits,request);
    double duration=0;auto start=request.from;
    for(std::size_t i=0;i<path.count;++i){duration+=control::JointTrajectory(start,path.legs[i].goal,path.legs[i].speed).durationS();start=path.legs[i].goal;}
    f.wait(static_cast<unsigned>(std::ceil(duration/.02))+path.count);
    expect(std::abs(f.can->q[1]+30*radians_per_degree)<.1*radians_per_degree,"script ends at access");
    f.request(1);f.settleWorker();
    for(unsigned n=0;n<700 && !f.view().float_prompt;++n)f.tick();
    expect(bool(f.view().float_prompt),"P3-T2 automatic home then support confirmation");
    expect(f.can->powered[0] && std::abs(f.can->q[1])<3*radians_per_degree,"Y before power off");
    f.confirm();f.wait(220);expect(f.view().stop_confirmed,"supported OFF after home");
}
[[maybe_unused]] void positionOnly()
{
    MovingFixture f(true);f.start();f.follow=false;
    f.request(2);f.settleWorker();expect(!f.view().float_prompt && f.can->powered[0],"FLOAT lock rejects before movement");
    f.can->v[0]=2;f.tick();f.tick();
    expect(f.view().float_phase==FloatPhase::Descent,"overspeed enters shared descent with null FLOAT setup");
    f.wait(30);f.request(1);f.confirm();f.wait(30);expect(f.view().stop_confirmed,"null FLOAT setup descent support OFF");
}
[[maybe_unused]] void jogAndCancel()
{
    MovingFixture f;f.start();f.request(6);f.confirm();f.settleWorker();f.wait(350);
    const auto start=f.can->q;
    FloatInputs w;w.jog_axis=0;w.jog_direction=1;
    f.tick(20ms,w);f.settleWorker();f.tick(20ms,w);f.settleWorker();
    f.tick(20ms,w);f.settleWorker();f.tick(20ms,w);f.settleWorker();
    FloatInputs other;other.jog_axis=2;other.jog_direction=1;f.tick(20ms,other);
    f.wait(100);
    expect(f.can->q[0]-start[0]<=4*radians_per_degree+.001,"P3-J1 four accepted presses move at most four degrees in total");
    if(f.can->q[0]-start[0]<radians_per_degree-.001)std::cerr<<"jog start="<<start[0]<<" end="<<f.can->q[0]<<" notice="<<f.view().float_notice<<" phase="<<unsigned(f.view().float_phase)<<"\n";
    expect(f.can->q[0]-start[0]>=radians_per_degree-.001,"P3-J1 one degree increments reach the wire");
    expect(std::abs(f.can->q[2]-start[2])<.001,"P3-J1 another axis refused while moving");
    f.request(4);f.confirm();FloatInputs stop;stop.stop=true;f.tick(20ms,stop);f.settleWorker();f.wait(25);
    const auto held=f.can->q;f.wait(100);expect(f.can->q==held,"cancelled late path result cannot start motion");
}
[[maybe_unused]] void shortRandom()
{
    constexpr std::uint32_t seed=20261202;std::mt19937 rng(seed);
    for(unsigned run=0;run<6;++run) {
        MovingFixture f;f.start();f.request(4);f.confirm();f.settleWorker();
        for(unsigned cycle=0;cycle<60;++cycle) {
            FloatInputs in;const auto choice=rng()%12;
            in.stop=choice==0;in.position_request=choice==1 ? 3 : 0;
            f.tick(choice==2 ? 61ms : 20ms,in);
            expect(f.can->count(3)==3,"P3-F1 no random re-enable");
            expect(f.view().float_phase==FloatPhase::Position,"P3-F1 STOP/delay stays powered POSITION");
        }
    }
    std::cout<<"P3 random seed "<<seed<<" (6 x 60 cycles)\n";
}

}
#ifndef RAVEN_MOTION_FIXTURE_ONLY
int main()
{
    const std::pair<const char*,void(*)()> tests[]={{"P3-G2/H1",pathTests},{"P3-S1",scriptStop},
        {"P3-T2",scriptHomeOff},{"POSITION-only",positionOnly},{"P3-J1",jogAndCancel},{"P3-F1 random",shortRandom}};
    bool failed=false;
    for(auto [name,test]:tests)try{test();std::cout<<name<<" PASS\n";}catch(const std::exception& e){
        failed=true;std::cerr<<name<<" FAIL: "<<e.what()<<'\n';}
    return failed ? 1 : 0;
}

#endif
