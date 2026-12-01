#pragma once
#include "raven_control/safety/path_checker.hpp"
#include <optional>

namespace raven_control::sources {
class MotionSource {
public:
    struct Tick {control::TrajectoryPoint target; double rate=0; bool moving=false; bool done=false;};
    void start(const safety::CheckedPath& path) noexcept;
    void stop() noexcept;
    void finishSegment() noexcept {finish_=true;}
    void cancel() noexcept;
    [[nodiscard]] Tick preview(double delta_s) noexcept;
    void commit() noexcept;
    [[nodiscard]] bool active() const noexcept {return active_;}
    [[nodiscard]] bool contactLeg() const noexcept {return active_ && path_.legs[index_].contact;}
    [[nodiscard]] safety::PathKind kind() const noexcept {return path_.request.kind;}
    [[nodiscard]] bool home() const noexcept {return path_.request.kind==safety::PathKind::Home;}
    [[nodiscard]] std::size_t segment() const noexcept {return index_;}
    [[nodiscard]] std::size_t remaining() const noexcept {return active_ ? path_.count-index_ : 0;}
    [[nodiscard]] double clearance() const noexcept {return path_.clearance_m;}
private:
    void enter() noexcept;
    safety::CheckedPath path_{};
    std::optional<control::TrajectoryCursor> cursor_;
    std::optional<control::TrajectoryCursor::Tick> preview_;
    dynamics::JointVector start_{};
    std::size_t index_=0;
    double dwell_s_=0, next_dwell_s_=0;
    bool dwelling_=false, active_=false, braking_=false, finish_=false;
};
}
