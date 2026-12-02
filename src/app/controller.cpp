#include "raven_control/app/controller.hpp"
#include "raven_control/app/terminal.hpp"

#include <cctype>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

namespace raven_control::app {
using namespace std::chrono_literals;

Controller::Controller(hal::MotorDriver& driver, control::MitCommandPipeline& pipeline,
                       config::MotorRuntimeConfig& config, const JointBindings& bindings,
                       const safety::JointLimiterMap& limits, const std::optional<MotionScript>& script)
    : driver_(driver), pipeline_(pipeline), config_(config), bindings_(bindings), limits_(limits), script_(script)
{
}

void Controller::showMenu() const
{
    const char* mode = mode_ == Mode::Off ? "OFF" : mode_ == Mode::Feedforward ? "FF" : "POSITION";
    std::cout << "\n[" << mode << "] 1 OFF | 2 FF | 3 POSITION | X 종료\n";
    if (mode_ == Mode::Off || mode_ == Mode::Feedforward)
        std::cout << "T Teach\n";
    if (mode_ != Mode::Off)
        std::cout << "G 중력보상 토글\n";
    if (mode_ == Mode::Position)
        std::cout << "P 녹화 재생 | S 자동 반복 | A 협조 동작 | I IK (미구현)\n"
                     "W/s 어깨 +/− | E/D 상완 −/+ | R/F 전완 +/− | / 각도 입력\n";
}

void Controller::saveLogs()
{
    saveSourceLogs(logs_);
}

void Controller::run()
{
    initializeControlStates(config_, bindings_, states_);
    requestInitialFeedback(driver_, config_.feedback_timeout, states_);
    showMenu();
    auto next_cycle = Clock::now();
    auto next_position_request = next_cycle;
    auto next_status = next_cycle;
    while (!done_ && !stop_requested) {
        std::optional<char> key;
        if (keyAvailable()) {
            key = readKey();
            if (!key)
                break;
        }

        refreshFeedback(driver_, config_, Clock::now(), next_position_request);
        if (key)
            processKey(*key);
        if (done_ || stop_requested)
            break;

        const auto now = Clock::now();
        switch (mode_) {
        case Mode::Off:
            break;
        case Mode::Feedforward:
        case Mode::Position:
            if (driver_.isEnabled())
                sendMultiControl(pipeline_, config_, states_, now);
            break;
        }

        if (!angle_entry_ && now >= next_status) {
            printStatus(driver_, bindings_, states_,
                        mode_ == Mode::Feedforward ? &pipeline_ : nullptr);
            next_status = now + 100ms;
        }
        next_cycle += config_.control_period;
        if (next_cycle <= now)
            next_cycle = now + config_.control_period;
        std::this_thread::sleep_until(next_cycle);
    }
}

void Controller::processKey(char key)
{
    if (confirm_off_) {
        confirm_off_ = false;
        if (key == ' ') {
            if (!driver_.stopAll())
                throw std::runtime_error("Failed to stop all motors");
            mode_ = Mode::Off;
            config_.position_control_enabled = false;
            initializeControlStates(config_, bindings_, states_);
            saveLogs();
            showMenu();
            return;
        }
        if (key != 'x' && key != 'X')
            return;
    }
    if (angle_entry_) {
        handleAngles(key);
        return;
    }

    if (recording_) {
        const auto feedback = mode_ == Mode::Off ? hal::MotorFeedbackSource::MechanicalPosition :
                                                   hal::MotorFeedbackSource::Operation;
        const auto positions = key == ' '
            ? readPositions(driver_, feedback, config_.feedback_timeout, Clock::now())
            : std::nullopt;
        const auto result = teachKey(*recording_, key, positions, limits_);
        if (result == TeachResult::Finished) {
            taught_ = std::move(*recording_);
            printSession(taught_);
        }
        if (result != TeachResult::Recording) {
            recording_.reset();
            showMenu();
        }
        return;
    }
    if (selected_source_) {
        const auto source = *selected_source_;
        selected_source_.reset();
        if (key == ' ') {
            runSource(source);
            return;
        }
        if (key == 'q' || key == 'Q')
            return;
    }
    mainKey(key);
}

void Controller::mainKey(char key)
{
    switch (key) {
    case 'x': case 'X':
        done_ = true;
        return;
    case '1':
        if (mode_ != Mode::Off) {
            confirm_off_ = true;
            std::cout << "\n팔을 받쳤으면 Space로 토크를 끄세요. 다른 키는 취소.\n" << std::flush;
        }
        return;
    case '2': case '3':
        if (selectPoweredMode(key == '2' ? Mode::Feedforward : Mode::Position,
                              mode_, driver_, pipeline_, config_, bindings_, states_))
            showMenu();
        return;
    case 'g': case 'G':
        if (mode_ != Mode::Off) {
            toggleGravity(pipeline_);
            if (mode_ == Mode::Feedforward)
                explainFeedforwardSettings(pipeline_.gravityConfig(), pipeline_.gravityEnabled());
        }
        return;
    case 't': case 'T':
        if (mode_ != Mode::Position) {
            recording_.emplace();
            printTeachKeys();
        }
        return;
    default:
        break;
    }

    if (mode_ != Mode::Position)
        return;
    if (key == 'I' || key == 'i') {
        std::cout << "\nIK 미구현\n";
    } else if (key == 'P' || key == 'p' || key == 'S' || key == 'A' || key == 'a') {
        const auto source = static_cast<char>(std::toupper(static_cast<unsigned char>(key)));
        if ((source == 'P' && taught_.poses.empty()) || (source == 'S' && !script_)) {
            std::cout << (source == 'P' ? "\n녹화 포즈 없음\n" : "\n실행 인자로 지정한 스크립트 없음\n");
            return;
        }
        if (!driver_.isEnabled() || driver_.feedbackHoldLatched())
            return;
        selected_source_ = source;
        std::cout << "\nSPACE: start from the current command | Q: cancel\n" << std::flush;
    } else if (key == '/') {
        angle_entry_.emplace();
        std::cout << "\nCMD (deg) > " << std::flush;
    } else {
        adjustTarget(states_, static_cast<char>(std::tolower(static_cast<unsigned char>(key))));
    }
}

void Controller::handleAngles(char key)
{
    if (key == '\n' || key == '\r') {
        JointVector targets{};
        if (!parseTargets(*angle_entry_, targets)) {
            std::cout << "\nExpected exactly three finite angles\n";
        } else if (!driver_.isEnabled()) {
            std::cout << "\nTargets ignored while motors are stopped\n";
        } else {
            for (std::size_t i = 0; i < targets.size(); ++i)
                states_[i].target_rad.store(degreesToRadians(targets[i]));
        }
        angle_entry_.reset();
    } else if (key == '\x1b') {
        angle_entry_.reset();
    } else if ((key == '\b' || key == 127) && !angle_entry_->empty()) {
        angle_entry_->pop_back();
        std::cout << "\b \b" << std::flush;
    } else if (std::isprint(static_cast<unsigned char>(key))) {
        angle_entry_->push_back(key);
        std::cout << key << std::flush;
    }
}

void Controller::runSource(char source)
{
    if (!driver_.isEnabled() || driver_.feedbackHoldLatched())
        return;
    SourceContext context{driver_, config_, bindings_, limits_, pipeline_, logs_, {}};
    auto current = setpoint(states_);
    SourceResult result;
    switch (source) {
    case 'P': result = playTeach(context, taught_, current); break;
    case 'S': result = playScript(context, *script_, current); break;
    default: result = playCoordinated(context, current); break;
    }
    if (result != SourceResult::Rejected)
        seedTargets(states_, current);
    showMenu();
    if (context.next_mode)
        mainKey(*context.next_mode);
}

}  // namespace raven_control::app
