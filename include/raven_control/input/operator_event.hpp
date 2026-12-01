#pragma once

#include <vector>

namespace raven_control::input {

enum class OperatorEvent { Off, Float, ResetFault, Confirm, Quit, Unavailable, Position, Home, Script, Playback, Jog,
    J0Plus, J0Minus, J1Minus, J1Plus, J2Plus, J2Minus,
    Teach, AddPoint, DeletePoint, SaveClip, DiscardClip };

struct OperatorEvents {
    std::vector<OperatorEvent> commands;
    bool stop = false;
    bool input_ended = false;
    bool english_keyboard_notice = false;
};

}  // namespace raven_control::input
