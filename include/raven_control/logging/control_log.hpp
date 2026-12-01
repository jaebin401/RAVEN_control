#pragma once

#include "raven_control/control/float_controller.hpp"
#include "raven_control/safety/safety_supervisor.hpp"

#include "raven_control/control/position_controller.hpp"
#include <functional>
#include <memory>

namespace raven_control::logging {

struct ControlSample {
    runtime::Clock::time_point time{};
    runtime::Clock::duration delay{};
    std::uint8_t phase = 0;
    const char* reason = ""; // Points to a static control-state label.
    double alpha = 0;
    bool stopped = false;
    bool fault = false;
    safety::FeedbackSet feedback{};
    control::FloatCommands requested{};
    dynamics::JointVector transmitted{};
    dynamics::JointVector transmitted_kd{};
    std::array<bool, 3> sent{};
    unsigned position_step=0,position_source=0;
    bool path_certified=false;
    std::size_t segment=0;
    int pending=0;
    bool position_locked=false;
    double brake_rate=0,certified_clearance_m=0;
    std::array<control::PositionCommand,3> position_requested{},position_sent{};
    dynamics::JointVector position_error{},drive_base{},drive_total{};
    std::array<bool,3> speed_limited{};
};

class ControlLog {
public:
    using Sink = std::function<bool(const ControlSample&)>;
    explicit ControlLog(const std::string& directory);
    explicit ControlLog(Sink sink);
    ~ControlLog();
    ControlLog(const ControlLog&) = delete;
    ControlLog& operator=(const ControlLog&) = delete;

    void push(const ControlSample& record) noexcept;
    // Call after the last push and after mechanical stop handling. Returns the
    // number of discarded and still unacknowledged records at the deadline.
    [[nodiscard]] std::uint64_t finish() noexcept;
    [[nodiscard]] bool healthy() const noexcept;
    [[nodiscard]] std::uint64_t lost() const noexcept;

private:
    void start(Sink sink);
    struct Shared;
    std::shared_ptr<Shared> shared_;
};

}  // namespace raven_control::logging
