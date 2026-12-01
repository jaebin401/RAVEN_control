#pragma once
#include "raven_control/control/joint_trajectory.hpp"
#include <algorithm>
#include <cmath>
namespace raven_control::control {
class JointJog {
public:
    struct Tick {TrajectoryPoint target;double speed;bool done;};
    void start(dynamics::JointVector from,dynamics::JointVector to,std::size_t axis,double vmax) noexcept
    {q_=from;goal_=to;axis_=axis;vmax_=vmax;speed_=0;active_=true;stopping_=false;}
    void stop() noexcept {stopping_=true;}
    void cancel() noexcept {active_=false;}
    bool active() const noexcept {return active_;}
    std::size_t axis() const noexcept {return axis_;}
    Tick preview(double delta_s) const noexcept {
        const double dt=std::clamp(delta_s,0.0,.04),distance=goal_[axis_]-q_[axis_];
        const double sign=std::copysign(1.0,distance),remaining=std::abs(distance);
        const double want=stopping_ ? 0 : std::min({vmax_,std::sqrt(1.6*remaining),dt>0 ? remaining/dt : 0});
        const double speed=std::clamp(want,std::max(0.0,speed_-dt),speed_+dt);
        auto q=q_;double advance=speed*dt;
        const bool done=(stopping_ && speed==0) || advance>=remaining || remaining<1e-12;
        q[axis_]+=sign*std::min(remaining,advance);
        TrajectoryPoint point{q,{}};point.velocities_rad_s[axis_]=done ? 0 : sign*speed;
        return {point,done ? 0 : speed,done};
    }
    void commit(const Tick& tick) noexcept {q_=tick.target.positions_rad;speed_=tick.speed;if(tick.done)active_=false;}
private:
    dynamics::JointVector q_{},goal_{};std::size_t axis_=0;double speed_=0,vmax_=0;bool active_=false,stopping_=false;
};
}
