#pragma once

#include <vector>

namespace raven_control::input {

enum class OperatorEvent { Off, Float, ResetFault, Confirm, Quit, Unavailable };

struct OperatorEvents {
    std::vector<OperatorEvent> commands;
    bool stop = false;
    bool input_ended = false;
    bool english_keyboard_notice = false;
};

}  // namespace raven_control::input
