#define RAVEN_MOTION_FIXTURE_ONLY
#include "p3_motion_test.cpp"
#undef RAVEN_MOTION_FIXTURE_ONLY
namespace {
struct Plant {
    MovingFixture f;
    double inertia,gravity,scale;
    std::optional<double> support=0.0;
    double torque=0;
    Plant(double i,double g,double s):inertia(i),gravity(g),scale(s) {
        f.follow=false;f.position.gravity_scale=scale;f.can->synthetic_torque=true;
        model().values={.1,-gravity/1.107,.1};
    }
    Model& model(){return static_cast<Model&>(*f.floating.model);}
    control::PositionCommand command(unsigned axis) const {
        for(auto it=f.can->out.rbegin();it!=f.can->out.rend();++it) if(type(it->frame)==1 && target(it->frame)==axis+1) {
            const auto& frame=it->frame;const auto velocity=word(frame,2);
            return {(word(frame,0)/32767.5-1)*720*radians_per_degree,
                velocity==32767 || velocity==32768 ? 0 : (velocity/32767.5-1)*44,
                word(frame,4)*500.0/65535,kd(frame),::torque(frame)};
        }
        return {};
    }
    void tick(FloatInputs input={}) {
        model().values[1]=-gravity/1.107*std::cos(f.can->q[1]);f.can->measured_torque[1]=torque;
        f.tick(20ms,input);
        for(unsigned axis:{0U,2U})if(f.can->powered[axis])f.can->q[axis]=command(axis).q_rad;
        if(!f.can->powered[1])return;
        const auto cmd=command(1);
        for(unsigned n=0;n<20;++n) {
            auto& q=f.can->q[1];auto& v=f.can->v[1];
            torque=cmd.kp_nm_rad*(cmd.q_rad-q)+cmd.kd_nm_s_rad*(cmd.speed_rad_s-v)+cmd.feedforward_nm;
            double force=torque+gravity*std::cos(q);
            const double friction=std::abs(v)<1e-5 ? std::clamp(force,-.216,.216) : std::copysign(.216,v);
            v+=(force-friction)/inertia*.001;q+=v*.001;
            if(support && q>*support){q=*support;if(v>0)v=0;}
        }
    }
    void wait(unsigned n){while(n--)tick();}
    void request(int key){FloatInputs in;in.position_request=key;in.request_position=key==3;in.request_off=key==1;tick(in);}
    void confirm(bool startup=false){const auto prompt=f.view().float_prompt;expect(bool(prompt),"physics confirmation");
        f.session->modes().armFloatPrompt(prompt->id,f.now);if(startup)wait(25);FloatInputs y;y.confirm=true;tick(y);}
    void start(){request(3);for(unsigned n=0;n<80 && !f.view().float_prompt;++n)tick();confirm(true);wait(130);
        expect(f.view().float_phase==FloatPhase::Position,"plant startup");}
    void worker(){for(unsigned n=0;n<8;++n){std::this_thread::sleep_for(1ms);tick();}}
};
void supportMatrix()
{
    unsigned combinations=0;
    for(double inertia:{.035,.2})for(double gravity:{1.30,1.49,1.65})for(double scale:{.8,1.0,1.1}) {
        for(int stand:{0,1,2,3,4}) {
            Plant p(inertia,gravity,scale);
            if(stand==3){p.support=-.5*radians_per_degree;p.f.can->q[1]=*p.support;}
            p.start();
            if(stand==0)p.support.reset();
            else p.support=(stand==1 ? 0 : stand==2 ? .3 : stand==3 ? -.5 : 1.0)*radians_per_degree;
            p.wait(20);p.request(1);p.confirm();p.wait(230);
            const bool should_stop=stand>=1 && stand<=3;
            if(p.f.view().stop_confirmed!=should_stop) {
                std::cerr<<"I="<<inertia<<" g="<<gravity<<" s="<<scale<<" stand="<<stand<<" state="<<p.f.view().float_notice<<'\n';
                throw std::runtime_error("P3-O1 support matrix");
            }
        }
        ++combinations;
    }
    std::cout<<"P3-O1 "<<combinations<<" plant combinations x 5 support conditions PASS\n";
}
void contactMatrix()
{
    for(double inertia:{.035,.2})for(double gravity:{1.30,1.49,1.65})for(double scale:{.8,1.0,1.1}) {
        for(int contact:{0,1,2}) {
            Plant p(inertia,gravity,scale);p.start();
            // Lift first through the HomePlanner-certified corridor, then request home.
            p.request(6);p.confirm();p.worker();p.wait(360);
            p.support=contact==0 ? std::optional<double>{} : std::optional<double>{(contact==1 ? -1 : -15)*radians_per_degree};
            p.request(8);p.worker();p.wait(600);
            if(contact==2) {
                expect(p.f.view().float_notice.find("잠긴")!=std::string::npos,"P3-H2 early contact locks");
                expect(std::abs(p.command(1).q_rad-p.f.can->q[1])<.15*radians_per_degree,"P3-H2 one-time release");
                const auto target=p.command(1).q_rad;p.wait(30);
                expect(std::abs(p.command(1).q_rad-target)<.03*radians_per_degree,"contact does not retry");
            } else {
                expect(p.f.view().float_phase==FloatPhase::Position,"P3-H2 home maintains power");
                expect(p.f.view().float_notice.find("잠긴")==std::string::npos,"P3-H2 normal home no false trip");
                if(contact==1)expect(std::abs(p.command(1).q_rad-p.f.can->q[1])<.3*radians_per_degree,
                    "P3-H2 one-degree-high support is relieved after arrival");
            }
        }
    }
    std::cout<<"P3-H2 18 plant combinations x 3 contact conditions PASS\n";
}
}
int main()
{
    bool failed=false;for(auto test:{supportMatrix,contactMatrix})try{test();}catch(const std::exception& e){failed=true;std::cerr<<e.what()<<'\n';}
    return failed ? 1 : 0;
}
