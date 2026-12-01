#define RAVEN_MOTION_FIXTURE_ONLY
#include "p3_motion_test.cpp"
#undef RAVEN_MOTION_FIXTURE_ONLY

namespace {
safety::FeedbackSet recordSamples(Clock::time_point now,std::uint64_t sequence,bool floating,JointVector q)
{
    safety::FeedbackSet samples{};
    for(std::size_t i=0;i<3;++i) {
        auto& s=samples[i];s.valid=true;s.operation_feedback_valid=floating;
        s.source=floating ? hal::MotorFeedbackSource::Operation : hal::MotorFeedbackSource::MechanicalPosition;
        s.position_rad=q[i];s.received_at=s.operation_received_at=now;s.sample_sequence=s.operation_sequence=sequence;
    }
    return samples;
}
void recorderTests()
{
    for(bool floating:{false,true}) {
        teach::PointRecorder r;Clock::time_point now{1s};
        expect(!r.candidate(now) && !r.clip().count,"P4-R1 no points before T");
        r.start(floating,now);
        for(unsigned n=1;n<=15;++n){now+=20ms;r.observe(recordSamples(now,n,floating,{.1,-.7,.3}),now);}
        expect(!r.candidate(now),"window begins after T; must cover full 300ms with fresh samples");
        now+=20ms;r.observe(recordSamples(now,16,floating,{.1,-.7,.3}),now);
        const auto point=r.candidate(now);expect(bool(point) && r.append(*point,now),"P4-R1 valid 300ms average");
        expect(!r.candidate(now),"P4-R2 no repeated point / half-second interval");
        const auto count=r.clip().count;r.start(floating,now);expect(r.clip().count==count,"held T does not reset");
        r.observe(recordSamples(now+20ms,18,!floating,{.1,-.7,.3}),now+20ms);
        expect(!r.candidate(now+20ms),"P4-R1 types never mixed");
        r.interrupt();expect(r.clip().count==1 && !r.recording(),"P4-R2 STOP retains unsaved points");
        r.eraseLast();expect(r.clip().count==0,"X deletes last point");r.discard();
    }
}
void recordingBoundaries()
{
    teach::PointRecorder r;Clock::time_point now{1s};r.start(false,now);std::uint64_t sequence=0;
    for(unsigned point=0;point<10;++point) {
        const JointVector q{point*.02,-.7,.3};
        for(unsigned n=0;n<26;++n){now+=20ms;r.observe(recordSamples(now,++sequence,false,q),now);}
        const auto candidate=r.candidate(now);expect(bool(candidate) && r.append(*candidate,now),"P4-R2 accepts points two through ten");
    }
    expect(r.clip().count==10 && !r.candidate(now),"P4-R2 rejects point eleven");
    r.eraseLast();expect(r.clip().count==9,"P4-R2 delete at ten");r.discard();expect(!r.clip().count,"P4-R2 discard");
    r.start(true,now);for(unsigned n=0;n<17;++n){now+=20ms;r.observe(recordSamples(now,++sequence,true,{.1,-.7,.3}),now);}
    expect(bool(r.candidate(now)),"P4-R1 FLOAT 60ms latest boundary base");
    expect(!r.candidate(now+61ms),"P4-R1 stale FLOAT refused without reserving Enter");
    r.interrupt();r.discard();r.start(false,now);
    for(unsigned n=0;n<17;++n){now+=20ms;r.observe(recordSamples(now,++sequence,false,{.1+(n%2 ? .6 : 0)*radians_per_degree,-.7,.3}),now);}
    expect(!r.candidate(now),"P4-R1 moving more than half degree refused");
}

teach::PointClip validClip()
{
    teach::PointClip clip;clip.identity=1234;clip.job=1;clip.created_unix_ns=1000000;clip.count=2;
    clip.points[0].q={.15,-.7,.3};clip.points[1].q={-.15,-.7,.3};return clip;
}
teach::SaveResult waitSaved(teach::ClipStorage& storage)
{
    for(unsigned n=0;n<2000;++n){if(auto r=storage.take())return *r;std::this_thread::sleep_for(1ms);}
    throw std::runtime_error("storage result deadline");
}
void storageTests()
{
    MovingFixture f;auto pattern=(std::filesystem::temp_directory_path()/"p4-storage-XXXXXX").string();
    expect(::mkdtemp(pattern.data())!=nullptr,"unique storage test directory");
    const std::filesystem::path base=pattern;
    std::filesystem::create_directories(base);
    auto clip=validClip();
    for(auto failure:{teach::ClipStorage::Failure::None,teach::ClipStorage::Failure::Write,
        teach::ClipStorage::Failure::Sync,teach::ClipStorage::Failure::Close,teach::ClipStorage::Failure::Readback,
        teach::ClipStorage::Failure::Publish,teach::ClipStorage::Failure::DirectorySync}) {
        const auto folder=(base/std::to_string(static_cast<int>(failure))).string();
        teach::ClipStorage storage(f.position,folder,failure);
        expect(storage.save(clip),"submit immutable clip");const auto saved=waitSaved(storage);
        expect(saved.success==(failure==teach::ClipStorage::Failure::None),"P4-R3 fail closed for every I/O stage");
        if(failure==teach::ClipStorage::Failure::None) {
            std::ifstream in(saved.path.data());std::stringstream data;data<<in.rdbuf();const auto original=data.str();
            expect(storage.save(clip),"same name second submission");const auto duplicate=waitSaved(storage);
            expect(!duplicate.success,"P4-R3 never overwrite existing file");
            std::ifstream again(saved.path.data());std::stringstream actual;actual<<again.rdbuf();
            expect(original==actual.str(),"existing bytes unchanged");
            ++clip.job;expect(storage.save(clip),"cancelled save submission");storage.cancel();
            const auto cancelled=waitSaved(storage);expect(!cancelled.success && cancelled.cancelled,"P4-R3 cancelled late result cannot register");
        }
    }
    {
        teach::ClipStorage slow(f.position,(base/"slow").string(),teach::ClipStorage::Failure::SlowWrite);
        clip.job+=10;
        const auto before=Clock::now();expect(slow.save(clip),"slow save accepted");
        expect(Clock::now()-before<1ms,"P4-R3 save submission never waits for disk");
        std::this_thread::sleep_for(20ms);slow.cancel();
        const auto result=waitSaved(slow);expect(!result.success && result.cancelled,"slow cancelled write cannot register");
    }
}
void validationResume()
{
    MovingFixture f;f.session.reset();
    auto folder=(std::filesystem::temp_directory_path()/"p4-resume-XXXXXX").string();
    expect(::mkdtemp(folder.data())!=nullptr,"unique resume directory");f.position.log_directory=folder;
    f.session=std::make_unique<MotorSession>(motors(),f.limits,[&]{return f.now;},nullptr,&f.log,&f.position);
    auto fake=std::make_unique<MockCan>(f.now);f.can=fake.get();f.can->position_wire_test=true;
    f.session->start(std::move(fake),f.now);f.tick();f.wait(30);
    FloatInputs action;action.teach_action=1;f.tick(20ms,action);
    for(double sign:{1.0,-1.0}) {
        f.can->q={sign*60*radians_per_degree,-5*radians_per_degree,20*radians_per_degree};
        f.wait(30);action.teach_action=2;f.tick(20ms,action);f.settleWorker();
    }
    expect(f.view().teach_points==2,"two individually safe points");
    action.teach_action=4;f.tick(20ms,action);
    for(unsigned n=0;n<40 && !f.view().teach_recording;++n)f.settleWorker();
    expect(f.view().teach_recording && f.view().teach_points==2,
        "plan P4: validation failure from recording returns to recording with points unchanged");
    action.teach_action=3;f.tick(20ms,action);expect(f.view().teach_points==1,"failed clip can be edited with X");
}

void runtimeTeach()
{
    MovingFixture f;
    // This fixture starts with teach storage disabled to keep unrelated tests file-free.
    // A dedicated session owns a pre-created temporary teach directory.
    f.session.reset();f.position.log_directory=(std::filesystem::temp_directory_path()/"p4-runtime").string();
    f.session=std::make_unique<MotorSession>(motors(),f.limits,[&]{return f.now;},nullptr,&f.log,&f.position);
    auto fake=std::make_unique<MockCan>(f.now);f.can=fake.get();f.can->position_wire_test=true;
    f.session->start(std::move(fake),f.now);f.tick();f.wait(30);
    FloatInputs action;action.teach_action=2;f.tick(20ms,action);expect(f.view().teach_points==0,"Enter before T");
    action.teach_action=1;f.tick(20ms,action);
    expect(f.view().teach_notice.find("녹화 중")!=std::string::npos,"T at supported OFF");
    f.can->q={.15,-.7,.3};f.wait(24);action.teach_action=2;f.tick(20ms,action);f.settleWorker();
    expect(f.view().teach_points==1,"OFF Type17 first point");
    f.can->q={-.15,-.7,.3};f.wait(30);f.tick(20ms,action);f.settleWorker();
    expect(f.view().teach_points==2,"OFF Type17 second point");
    f.request(3);expect(f.view().float_phase==FloatPhase::Off,"P4-R2 unsaved points block POSITION");
    action.teach_action=4;f.tick(20ms,action);
    for(unsigned n=0;n<80 && f.view().teach_notice.find("저장 완료")==std::string::npos;++n)f.settleWorker();
    expect(f.view().teach_notice.find("저장 완료")!=std::string::npos,"P4-R3 full validated storage before registration");
    f.can->q={};f.wait(25);f.start();f.request(5);f.confirm();f.settleWorker();
    f.wait(600);
    expect(std::abs(f.can->q[0]+.15)<.002 && std::abs(f.can->q[1]+.7)<.002,"P4-P2 final point HOLD");
    const auto end=f.can->q;f.wait(50);expect(f.can->q==end,"P4-P2 no automatic repeat");
    f.request(5);f.confirm();f.settleWorker();f.wait(15);FloatInputs stop;stop.stop=true;f.tick(20ms,stop);f.wait(20);
    const auto stopped=f.can->q;f.wait(50);expect(f.can->q==stopped,"P4-P2 shared braking does not restart playback");
    ++f.position.identity;f.request(5);expect(!f.view().float_prompt,"P4-P1 changed identity rejects before Y or motion");
}
}
int main()
{
    const std::pair<const char*,void(*)()> tests[]={{"P4-R1/R2",recorderTests},{"P4-R1/R2 boundaries",recordingBoundaries},{"P4-R3",storageTests},{"P4 recording validation recovery",validationResume},{"P4-P1/P2 runtime",runtimeTeach}};
    bool failed=false;for(auto [name,test]:tests)try{test();std::cout<<name<<" PASS\n";}
        catch(const std::exception& e){failed=true;std::cerr<<name<<" FAIL: "<<e.what()<<'\n';}
    return failed ? 1 : 0;
}
