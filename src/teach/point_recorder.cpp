#include "raven_control/teach/point_recorder.hpp"
#include "raven_control/runtime/robot_state.hpp"
#include <algorithm>
#include <cmath>
namespace raven_control::teach {
using namespace std::chrono_literals;
void PointRecorder::start(bool floating,runtime::Clock::time_point now) noexcept
{
    if(recording_ || clip_.count)return;
    clearHistory();recording_=true;floating_=floating;started_=now;
}
void PointRecorder::observe(const safety::FeedbackSet& samples,runtime::Clock::time_point now) noexcept
{
    if(!recording_)return;
    for(std::size_t i=0;i<3;++i) {
        auto& h=history_[i];const auto& sample=samples[i];
        const auto at=floating_ ? sample.operation_received_at : sample.received_at;
        const auto sequence=floating_ ? sample.operation_sequence : sample.sample_sequence;
        const bool source=floating_ ? sample.source==hal::MotorFeedbackSource::Operation && sample.operation_feedback_valid :
            sample.source==hal::MotorFeedbackSource::MechanicalPosition;
        const auto age=floating_ ? 60ms : 100ms;
        if(!source || !sample.valid || !std::isfinite(sample.position_rad) || at>now || now-at>age) {h.size=0;continue;}
        if(at<=started_ || sequence==h.sequence)continue;
        h.sequence=sequence;
        if(h.size && at-h.samples[(h.begin+h.size-1)%h.samples.size()].at>age)h.size=0;
        while(h.size>1 && h.samples[(h.begin+1)%h.samples.size()].at<=now-300ms){h.begin=(h.begin+1)%h.samples.size();--h.size;}
        if(h.size==h.samples.size()){h.begin=(h.begin+1)%h.samples.size();--h.size;}
        h.samples[(h.begin+h.size++)%h.samples.size()]={sample.position_rad,at};
    }
}
std::optional<RecordedPoint> PointRecorder::candidate(runtime::Clock::time_point now) const noexcept
{
    if(!recording_ || clip_.count>=10 || (last_added_ && now-*last_added_<500ms))return std::nullopt;
    RecordedPoint point;point.floating=floating_;
    for(std::size_t i=0;i<3;++i) {
        const auto& h=history_[i];
        if(h.size<3 || h.samples[h.begin].at>now-300ms)return std::nullopt;
        const auto& last=h.samples[(h.begin+h.size-1)%h.samples.size()];
        if(last.at>now || now-last.at>(floating_ ? 60ms : 100ms))return std::nullopt;
        double low=0,high=0,sum=0;std::size_t count=0;
        for(std::size_t n=0;n<h.size;++n) {
            const auto& value=h.samples[(h.begin+n)%h.samples.size()];
            if(value.at<now-300ms)continue; // predecessor proves coverage only
            if(!count)low=high=value.q;else {low=std::min(low,value.q);high=std::max(high,value.q);}
            sum+=value.q;++count;
        }
        if(count<3 || high-low>.5*runtime::radians_per_degree)return std::nullopt;
        point.q[i]=sum/count;point.observed[i]=last.at;
    }
    if(clip_.count) {
        bool different=false;for(std::size_t i=0;i<3;++i)
            different|=std::abs(point.q[i]-clip_.points[clip_.count-1].q[i])>=runtime::radians_per_degree;
        if(!different)return std::nullopt;
    }
    return point;
}
bool PointRecorder::append(const RecordedPoint& point,runtime::Clock::time_point now) noexcept
{
    if(!recording_ || clip_.count>=10 || point.floating!=floating_ || (last_added_ && now-*last_added_<500ms))return false;
    clip_.points[clip_.count++]=point;last_added_=now;return true;
}
}
