#pragma once
#include "raven_control/config/position_setup.hpp"
#include "raven_control/control/joint_trajectory.hpp"
#include <atomic>
#include <memory>

namespace raven_control::safety {
enum class PathKind { Home, Script, Playback, Lift, Jog, Point };
struct PathLeg {
    dynamics::JointVector goal{};
    dynamics::JointVector speed{};
    double dwell_s=0;
    bool contact=false;
    bool boundary=true;
    double requested_seconds=0;
};
struct PathRequest {
    std::uint64_t id=0, identity=0;
    PathKind kind=PathKind::Home;
    dynamics::JointVector from{};
    std::array<dynamics::JointVector,10> points{};
    std::size_t count=0;
    std::array<double,10> transition_s{},dwell_s{};
};
struct CheckedPath {
    PathRequest request;
    std::array<PathLeg,16> legs{};
    std::size_t count=0;
    const char* error=nullptr;
    double clearance_m=0;
};
// Immutable configuration, bounded mailboxes, a worker started before power-on.
// No model, motor or CAN calls occur on this worker.
class PathChecker {
public:
    PathChecker(const config::PositionSetup& setup, std::uint64_t identity);
    ~PathChecker();
    PathChecker(const PathChecker&)=delete;
    PathChecker& operator=(const PathChecker&)=delete;
    [[nodiscard]] bool submit(PathRequest request) noexcept;
    [[nodiscard]] std::optional<CheckedPath> take() noexcept;
    void cancel() noexcept;
    [[nodiscard]] std::uint64_t identity() const noexcept {return identity_;}
    [[nodiscard]] static CheckedPath check(const StandGuard& stand, const control::PositionLimits& limits,
        const PathRequest& request, const std::atomic<std::uint64_t>* generation=nullptr,
        std::uint64_t ticket=0) noexcept;
private:
    struct Shared;
    std::shared_ptr<Shared> shared_;
    std::uint64_t identity_;
};
}
