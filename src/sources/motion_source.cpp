#include "raven_control/sources/motion_source.hpp"
#include <algorithm>
#include <cmath>
namespace raven_control::sources {
void MotionSource::start(const safety::CheckedPath& path) noexcept
{
    path_=path; start_=path.request.from; index_=0; active_=path.count>0 && !path.error;
    braking_=finish_=dwelling_=false; dwell_s_=0; preview_.reset(); cursor_.reset();
    if(active_) enter();
}
void MotionSource::enter() noexcept
{
    cursor_.emplace(control::JointTrajectory(start_,path_.legs[index_].goal,path_.legs[index_].speed,path_.legs[index_].requested_seconds));
    dwelling_=false; dwell_s_=0;
}
void MotionSource::cancel() noexcept {active_=false;cursor_.reset();preview_.reset();}
void MotionSource::stop() noexcept
{
    if(!active_ || braking_) return;
    braking_=true; finish_=true;
    if(dwelling_) cancel(); else cursor_->stop();
}
MotionSource::Tick MotionSource::preview(double delta_s) noexcept
{
    if(!active_) return {};
    if(dwelling_) {
        next_dwell_s_=dwell_s_+std::clamp(delta_s,0.0,.04);
        return {{path_.legs[index_].goal,{}},0,false,next_dwell_s_>=path_.legs[index_].dwell_s};
    }
    preview_=cursor_->preview(delta_s);
    return {preview_->target,preview_->rate,true,preview_->finished};
}
void MotionSource::commit() noexcept
{
    if(!active_) return;
    bool end=false;
    if(dwelling_) {dwell_s_=next_dwell_s_; end=dwell_s_>=path_.legs[index_].dwell_s;}
    else if(preview_) {
        cursor_->commit(*preview_); end=preview_->finished;
        if(end && !braking_ && path_.legs[index_].dwell_s>0) {
            dwelling_=true;dwell_s_=0;end=false;
        }
    }
    if(end) {
        if(braking_ || (finish_ && path_.legs[index_].boundary) || index_+1==path_.count) cancel();
        else {start_=path_.legs[index_++].goal; enter();}
    }
    preview_.reset();
}
}
