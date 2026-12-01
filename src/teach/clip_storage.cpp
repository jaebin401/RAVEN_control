#include "raven_control/teach/clip_storage.hpp"
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <thread>
#include <fcntl.h>
#include <unistd.h>
namespace raven_control::teach {
struct ClipStorage::Shared {
    Shared(const config::PositionSetup& setup,std::string folder,Failure fail)
        :stand(*setup.stand),limits(setup.limits),directory(std::move(folder)),failure(fail){}
    safety::StandGuard stand;control::PositionLimits limits;std::string directory;Failure failure;
    std::atomic<unsigned> state{0};std::atomic<bool> done{false};std::atomic<std::uint64_t> generation{1};
    std::uint64_t submitted=0;PointClip clip;SaveResult result;
};
namespace {
std::string encode(const PointClip& clip)
{
    std::ostringstream out;out<<std::setprecision(17)<<"version: 1\ncreated_unix_ns: "<<clip.created_unix_ns
        <<"\nidentity: \""<<std::hex<<clip.identity<<std::dec<<"\"\nunit: rad\nframe: base_link\n"
        <<"joints: [shoulder_Joint, upperArm_Joint, foreArm_Joint]\npoints:\n";
    for(std::size_t n=0;n<clip.count;++n) {
        const auto& p=clip.points[n];out<<"  - q: ["<<p.q[0]<<", "<<p.q[1]<<", "<<p.q[2]<<"]\n"
            <<"    stage: "<<(p.floating ? "FLOAT" : "OFF")<<"\n    feedback_type: "<<(p.floating ? 2 : 17)<<"\n    observed_us: [";
        for(std::size_t i=0;i<3;++i)out<<(i ? ", " : "")<<std::chrono::duration_cast<std::chrono::microseconds>(p.observed[i].time_since_epoch()).count();
        out<<"]\n";
    }
    return out.str();
}
SaveResult persist(const PointClip& clip,const std::string& directory,ClipStorage::Failure failure)
{
    using Failure=ClipStorage::Failure;
    SaveResult result;result.clip=clip;
    const auto final=directory+"/clip-"+std::to_string(clip.created_unix_ns)+"-"+std::to_string(clip.job)+".yaml";
    std::snprintf(result.path.data(),result.path.size(),"%s",final.c_str());
    auto temporary=directory+"/.clip-XXXXXX";
    int fd=::mkstemp(temporary.data());
    if(fd<0){result.error="저장 임시 파일 생성 실패";return result;}
    const auto data=encode(clip);const char* error=nullptr;
    std::size_t written=0;
    while(written<data.size()) {
        if(failure==Failure::Write){error="쓰기 실패";break;}
        const auto count=::write(fd,data.data()+written,data.size()-written);
        if(count<0 && errno==EINTR)continue;
        if(count<=0){error="쓰기 실패";break;}written+=static_cast<std::size_t>(count);
    }
    if(!error && (failure==Failure::Sync || ::fsync(fd)!=0))error="파일 fsync 실패";
    const int closed=::close(fd);
    if(!error && (failure==Failure::Close || closed!=0))error="파일 닫기 실패";
    if(!error) {
        std::ifstream in(temporary,std::ios::binary);std::ostringstream actual;actual<<in.rdbuf();
        if(failure==Failure::Readback || !in || actual.str()!=data)error="저장 읽기 비교 실패";
    }
    // link() is atomic and fails on EEXIST. Neither rename nor check-then-rename is used.
    if(!error && (failure==Failure::Publish || ::link(temporary.c_str(),final.c_str())!=0))error="최종 이름 지정 실패 · 기존 파일 보존";
    ::unlink(temporary.c_str());
    if(!error) {
        const int folder=::open(directory.c_str(),O_RDONLY|O_DIRECTORY|O_CLOEXEC);
        if(folder<0)error="폴더 열기 실패 · 최종 파일은 남아 있을 수 있음";
        else {
            if(failure==Failure::DirectorySync || ::fsync(folder)!=0)error="폴더 fsync 실패 · 파일 위치 확인 · 재생 불가";
            if(::close(folder)!=0 && !error)error="폴더 닫기 실패";
        }
    }
    result.error=error;result.success=!error;return result;
}
}
ClipStorage::ClipStorage(const config::PositionSetup& setup,std::string directory,Failure failure)
    :shared_(std::make_shared<Shared>(setup,std::move(directory),failure))
{
    std::filesystem::create_directories(shared_->directory);
    std::thread([s=shared_]{
        while(!s->done.load(std::memory_order_acquire)) {
            unsigned expected=1;
            if(!s->state.compare_exchange_strong(expected,2,std::memory_order_acq_rel)) {
                std::this_thread::sleep_for(std::chrono::milliseconds{1});continue;
            }
            try {
                safety::PathRequest request;request.identity=s->clip.identity;request.kind=safety::PathKind::Playback;
                request.from={0,s->stand.accessJ1Rad(),0};request.count=s->clip.count;
                for(std::size_t n=0;n<request.count && n<10;++n)request.points[n]=s->clip.points[n].q;
                const auto path=safety::PathChecker::check(s->stand,s->limits,request,&s->generation,s->submitted);
                if(path.error || request.count<2) {s->result={};s->result.clip=s->clip;s->result.error=path.error ? path.error : "2포인트 이상 필요";s->result.validation_failed=true;}
                else {
                    if(s->failure==Failure::SlowWrite)std::this_thread::sleep_for(std::chrono::milliseconds{250});
                    s->result=persist(s->clip,s->directory,s->failure);
                }
            } catch(...) {s->result={};s->result.clip=s->clip;s->result.error="저장 예외 · 이전 동작 보존";}
            s->result.cancelled=s->submitted!=s->generation.load();
            if(s->result.cancelled)s->result.success=false;
            s->state.store(3,std::memory_order_release);
        }
    }).detach();
}
ClipStorage::~ClipStorage(){shared_->done.store(true);cancel();}
bool ClipStorage::save(const PointClip& clip) noexcept
{
    if(shared_->state.load(std::memory_order_acquire)!=0 || clip.count<2 || clip.count>10)return false;
    shared_->clip=clip;shared_->submitted=shared_->generation.load();shared_->state.store(1,std::memory_order_release);return true;
}
std::optional<SaveResult> ClipStorage::take() noexcept
{
    if(shared_->state.load(std::memory_order_acquire)!=3)return std::nullopt;
    auto result=shared_->result;result.cancelled|=shared_->submitted!=shared_->generation.load();
    if(result.cancelled)result.success=false;
    shared_->state.store(0,std::memory_order_release);return result;
}
void ClipStorage::cancel() noexcept {++shared_->generation;}
bool ClipStorage::busy() const noexcept{return shared_->state.load(std::memory_order_acquire)!=0;}
}
