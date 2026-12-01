// Reuse the established fake CAN and clock, without changing the P2 scenarios.
#define main p2_fixture_main
#include "p2_float_test.cpp"
#undef main

namespace {
void startPosition(Fixture& f)
{
    FloatInputs request;
    request.request_position = true;
    f.tick(20ms, request);
    for (unsigned i=0; i<80 && !f.view().float_prompt; ++i) f.tick();
    f.confirm(500ms);
    f.wait(2500ms);
    expect(f.phase()==FloatPhase::Position, "POSITION expected");
}
double lastTarget(const Fixture& f, unsigned axis)
{
    for (auto it=f.can->out.rbegin(); it!=f.can->out.rend(); ++it)
        if (type(it->frame)==1 && target(it->frame)==axis+1)
            return (word(it->frame,0)/32767.5-1)*720*radians_per_degree;
    throw std::runtime_error("missing MIT");
}
[[maybe_unused]] void h1()
{
    for (bool to_float : {false,true}) for (unsigned axis=0;axis<3;++axis)
        for (double direction : {-1.0,1.0}) {
            Fixture f(0ms,false,true,nullptr,true); startPosition(f);
            FloatInputs req; req.request_float=to_float; req.request_off=!to_float;
            f.tick(20ms,req); f.confirm(); f.wait(to_float ? 400ms : 2900ms);
            f.can->q[axis]=direction*(to_float ? 1.2 : 2.2)*radians_per_degree;
            f.tick();
            expect(f.phase()==FloatPhase::Position && f.can->kd_sent[axis]>0,
                   "movement during gain reduction must Restore");
            f.wait(1600ms);
            expect(f.phase()==FloatPhase::Position && f.can->powered[axis], "must not power off or enter FLOAT");
        }
}
[[maybe_unused]] void h2()
{
    for (unsigned axis=0;axis<3;++axis) for (auto duration : {80ms,120ms,200ms,280ms}) {
        Fixture f(0ms,false,true,nullptr,true); startPosition(f);
        f.can->quiet[axis]=true; f.wait(duration);
        expect(f.phase()==FloatPhase::Position, "stale HOLD must not descend");
        const auto before=f.can->count(1); f.tick();
        expect(f.can->count(1)==before+3,"stale HOLD sends all axes");
    }
}
[[maybe_unused]] void h3()
{
    for (unsigned axis=0;axis<3;++axis) {
        Fixture f(0ms,false,true,nullptr,true); startPosition(f);
        f.can->q[axis]=2.8*radians_per_degree; f.wait(400ms);
        expect(f.view().float_notice.find("잠긴")!=std::string::npos,"three new errors must lock HOLD");
        expect(std::abs(lastTarget(f,axis)-f.can->q[axis])<0.2*radians_per_degree,"one-time force release");
    }
}
[[maybe_unused]] void h4()
{
    Fixture f(0ms,false,true,nullptr,true); startPosition(f);
    f.can->q[1]=7.6*radians_per_degree; f.tick(); const auto moved=lastTarget(f,1);
    f.can->q[1]=4*radians_per_degree; f.tick();
    expect(lastTarget(f,1)>=moved-0.1*radians_per_degree,"capped target must not return to old target");
}
[[maybe_unused]] void h5()
{
    Fixture f(0ms,false,true,nullptr,true); startPosition(f); f.offRequest(); f.confirm();
    f.can->q[1]=0.7*radians_per_degree;
    const auto before=f.can->count(1); f.tick();
    expect(f.can->count(1)==before+3,"support failure sends Restore in same cycle");
}
[[maybe_unused]] void h6()
{
    Fixture f(0ms,false,true,nullptr,true); startPosition(f);
    FloatInputs eof; eof.disconnected=true; f.tick(20ms,eof); f.wait(400ms);
    f.offRequest();
    expect(!f.view().float_prompt,"locked HOLD rejects OFF");
    FloatInputs three; three.request_position=true; f.tick(20ms,three);
    expect(!f.view().float_prompt,"disconnected input cannot unlock");
}
[[maybe_unused]] void h7()
{
    Fixture f(0ms,false,true,nullptr,true);
    FloatInputs three; three.request_position=true; f.tick(20ms,three);
    for(unsigned i=0;i<80 && !f.view().float_prompt;++i) f.tick(); f.confirm(500ms); f.wait(1500ms);
    FloatInputs quit; quit.quit=true; f.tick(20ms,quit); f.wait(1400ms);
    expect(bool(f.view().float_prompt),"quit during alpha ramp survives until safe HOLD");
    expect(f.can->powered[0],"quit requires fresh support confirmation");
}
[[maybe_unused]] void h8()
{
    for (double voltage : {33.0,36.0}) {
        Fixture f(0ms,false,true,nullptr,true); startPosition(f);
        f.can->voltage[0]=voltage; f.wait(300ms);
        expect(f.view().float_notice.find(voltage>=35 ? "E-Stop" : "전압")!=std::string::npos,
               "voltage warning must be visible");
        expect(f.can->powered[0],"voltage warning must keep support torque");
    }
}
[[maybe_unused]] void h9()
{
    auto floating=setup(); auto position=positionFixture(floating,true);
    JointVector low{-2.965467,-3.37,-0.07},high{2.965467,.07,3.37};
    for (double j0 : {-3.0,0.0,3.0}) for(double j2 : {-3.0,-2.5,0.0,3.0}) {
        for(double j1:{-3.0,0.0,3.0}) {
            const JointVector q{j0*radians_per_degree,j1*radians_per_degree,j2*radians_per_degree};
            expect(bool(position.stand->planHome(q,low,high)),"home lift accepts stationary edge joint");
        }
    }
}
[[maybe_unused]] void h10()
{
    auto floating=setup();
    const auto path=std::filesystem::temp_directory_path()/"p3-missing-position.yaml";
    {std::ofstream out(path); out<<"float_enabled: false\nstand: []\n";}
    const auto result=config::preparePosition(path.string(),motors(),jointLimits(),floating);
    expect(!result.available() && std::any_of(result.reasons.begin(),result.reasons.end(),[](const auto& s){
        return s.find("geometry_source")!=std::string::npos;}),"missing block must collect later stand reasons");
}
}
#ifndef RAVEN_P3_FIXTURE_ONLY
int main()
{
    const std::pair<const char*,void(*)()> cases[]={{"H-1",h1},{"H-2",h2},{"H-3",h3},{"H-4",h4},
        {"H-5",h5},{"H-6",h6},{"H-7",h7},{"H-8",h8},{"H-9",h9},{"H-10",h10}};
    bool failed=false;
    for(auto [id,run]:cases) try {run(); std::cout<<id<<" PASS\n";}
        catch(const std::exception& e) {failed=true;std::cerr<<id<<" FAIL: "<<e.what()<<'\n';}
    return failed ? 1 : 0;
}

#endif
