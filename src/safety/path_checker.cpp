#include "raven_control/safety/path_checker.hpp"
#include "raven_control/runtime/robot_state.hpp"
#include <algorithm>
#include <cmath>
#include <thread>
#include <limits>

namespace raven_control::safety {
using dynamics::JointVector;
using runtime::radians_per_degree;
struct PathChecker::Shared {
    Shared(const config::PositionSetup& setup): stand(*setup.stand), limits(setup.limits) {}
    StandGuard stand;
    control::PositionLimits limits;
    std::atomic<unsigned> state{0}; // idle, submitted, working, result
    std::atomic<bool> done{false};
    std::atomic<std::uint64_t> generation{1};
    std::uint64_t submitted_generation=0;
    PathRequest request;
    CheckedPath result;
};
PathChecker::PathChecker(const config::PositionSetup& setup,std::uint64_t identity)
    : shared_(std::make_shared<Shared>(setup)),identity_(identity)
{
    std::thread([s=shared_]{
        while (!s->done.load(std::memory_order_acquire)) {
            unsigned expected=1;
            if (s->state.compare_exchange_strong(expected,2,std::memory_order_acq_rel)) {
                s->result=check(s->stand,s->limits,s->request,&s->generation,s->submitted_generation);
                s->state.store(3,std::memory_order_release);
            } else std::this_thread::sleep_for(std::chrono::milliseconds{1});
        }
    }).detach();
}
PathChecker::~PathChecker(){ shared_->done.store(true); cancel(); }
bool PathChecker::submit(PathRequest request) noexcept
{
    if(shared_->state.load(std::memory_order_acquire)!=0 || request.identity!=identity_) return false;
    shared_->request=request;
    shared_->submitted_generation=shared_->generation.load();
    shared_->state.store(1,std::memory_order_release);
    return true;
}
void PathChecker::cancel() noexcept { ++shared_->generation; }
std::optional<CheckedPath> PathChecker::take() noexcept
{
    if(shared_->state.load(std::memory_order_acquire)!=3) return std::nullopt;
    auto result=shared_->result;
    if(shared_->submitted_generation!=shared_->generation.load()) result.error="취소된 경로 검사";
    shared_->state.store(0,std::memory_order_release);
    return result;
}
CheckedPath PathChecker::check(const StandGuard& stand,const control::PositionLimits& limits,
    const PathRequest& request,const std::atomic<std::uint64_t>* generation,std::uint64_t ticket) noexcept
{
    CheckedPath result; result.request=request; result.clearance_m=std::numeric_limits<double>::infinity();
    const auto cancel=[&]{return generation && generation->load()!=ticket;};
    const auto fail=[&](const char* error){result.error=error;result.count=0;return result;};
    JointVector low{},high{},speed{};
    for(std::size_t i=0;i<3;++i) {
        low[i]=limits.axes[i].soft_min_rad; high[i]=limits.axes[i].soft_max_rad;
        speed[i]=limits.axes[i].max_speed_rad_s;
        if(!std::isfinite(request.from[i]) || request.from[i]<low[i] || request.from[i]>high[i])
            return fail("출발 자세가 관절 한계 밖입니다.");
    }
    if(request.kind==PathKind::Point) {
        for(std::size_t i=0;i<3;++i)
            if(request.from[i]<low[i]+2*radians_per_degree || request.from[i]>high[i]-2*radians_per_degree)
                return fail("녹화 포인트의 관절 여유가 2도 미만입니다.");
        if(stand.inHomeCorridor(request.from) || stand.clearance(request.from)<stand.requiredClearanceM())
            return fail("홈 통로 또는 받침대 근처 포인트는 녹화하지 않습니다.");
        return result;
    }
    auto start=request.from;
    const auto append=[&](const JointVector& end,double limit,bool contact,bool boundary,double dwell,double seconds=0){
        if(result.count>=result.legs.size() || cancel()) return false;
        JointVector cap=speed;
        for(auto& v:cap) v=std::min(v,limit);
        result.legs[result.count++]={end,cap,dwell,contact,boundary,seconds}; start=end;
        return true;
    };
    if(request.kind==PathKind::Home) {
        const auto home=stand.planHome(start,low,high);
        if(!home) return fail("안전한 홈 경로가 없습니다. HOLD 유지");
        for(std::size_t i=0;i<home->count;++i) {
            const auto& leg=home->legs[i];
            result.clearance_m=std::min(result.clearance_m,leg.clearance_m);
            if(!append(leg.goal_rad,leg.speed_rad_s,leg.final_approach,
                !leg.final_approach || i+1==home->count,0)) return fail("홈 검사 취소 또는 계산 한도");
        }
        if(!std::isfinite(result.clearance_m))result.clearance_m=stand.clearance(request.from);
        return result;
    }
    if(request.kind==PathKind::Jog && stand.inHomeCorridor(start) && start[1]>stand.accessJ1Rad())
        return fail("홈 통로에서는 조그 금지 · H");
    if(request.kind!=PathKind::Jog && stand.inHomeCorridor(start) && start[1]>stand.accessJ1Rad()) {
        const auto lift=StandGuard::HomePlanner(stand).lift(start,low,high);
        if(lift)result.clearance_m=std::min(result.clearance_m,lift->clearance_m);
        if(!lift || !append(lift->goal_rad,lift->speed_rad_s,false,true,0))
            return fail("홈 통로 들어 올리기 경로를 확인할 수 없습니다.");
    }
    if(request.kind==PathKind::Lift) {
        if(!std::isfinite(result.clearance_m))result.clearance_m=stand.clearance(request.from);
        return result;
    }
    if(request.count==0 || request.count>10) return fail("경로 포인트 개수 오류");
    if(request.kind==PathKind::Script && request.points[0]!=JointVector{0,stand.accessJ1Rad(),0})
        return fail("자동 반복 첫 포인트가 접근 자세와 다릅니다.");
    for(std::size_t n=0;n<request.count;++n) {
        if(cancel()) return fail("경로 검사 취소");
        const auto& end=request.points[n];
        for(std::size_t i=0;i<3;++i) {
            const double margin=2*radians_per_degree;
            if(!std::isfinite(end[i]) || end[i]<low[i]+margin || end[i]>high[i]-margin)
                return fail("포인트의 관절 여유가 2도 미만입니다.");
            if((start[i]<low[i]+margin && end[i]<start[i]) || (start[i]>high[i]-margin && end[i]>start[i]))
                return fail("출발 관절 여유가 줄어드는 경로입니다.");
        }
        const bool recovery=request.kind==PathKind::Jog && request.count==1 &&
            stand.clearance(start)<stand.requiredClearanceM();
        double bound=std::numeric_limits<double>::infinity();
        if(!(recovery ? stand.certifiesRecoveryJog(start,end) : stand.certifies(start,end,4096,&bound)))
            return fail(recovery ? "탈출 조그를 확인할 수 없습니다. 팔을 받치고 E-Stop을 판단하세요." :
                "거리 경로 검사 실패 · H로 홈에 간 뒤 다시 시도하세요.");
        if((request.kind==PathKind::Script || request.kind==PathKind::Playback) && !stand.planHome(end,low,high))
            return fail("포인트에서 홈으로 돌아갈 수 없습니다.");
        if(!std::isfinite(request.transition_s[n]) || !std::isfinite(request.dwell_s[n]) ||
            request.transition_s[n]<0 || request.dwell_s[n]<0)return fail("경로 시간 오류");
        if(recovery)bound=stand.clearance(start)-.001;
        if(!append(end,0.35,false,true,request.kind==PathKind::Playback ? .5 : request.dwell_s[n],request.transition_s[n]))
            return fail("경로 계산 한도 또는 취소");
        result.clearance_m=std::min(result.clearance_m,bound);
    }
    if(request.kind==PathKind::Script && !stand.certifies(start,request.points[0]))
        return fail("반복 연결 경로 검사 실패");
    return result;
}
}
