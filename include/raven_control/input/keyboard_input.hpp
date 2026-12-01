#pragma once

#include "raven_control/input/operator_event.hpp"

#include <array>
#include <chrono>
#include <optional>
#include <string_view>
#include <termios.h>

namespace raven_control::input {

class KeyParser {
public:
    using Clock = std::chrono::steady_clock;
    static constexpr std::size_t max_bytes_per_cycle = 16;

    [[nodiscard]] OperatorEvents parse(
        std::string_view bytes, Clock::time_point now, bool input_ended = false);

private:
    enum class State { Normal, Escape, EscapeSequence, Utf8, Discard, Mouse };
    static constexpr auto quiet_time = std::chrono::milliseconds{100};
    // A normal TTY reports repeated characters, with no key-release event.
    static constexpr auto confirm_gap = std::chrono::milliseconds{2500};
    static constexpr auto reset_key_repeat_gap = std::chrono::milliseconds{650};

    bool markPress(std::optional<Clock::time_point>& last, Clock::time_point now,
                   Clock::duration gap);
    void ignoreText(OperatorEvents& events);
    void discardUntilQuiet(Clock::time_point now) noexcept;

    State state_ = State::Normal;
    Clock::time_point deadline_{};
    unsigned utf8_remaining_ = 0;
    unsigned char utf8_min_ = 0x80;
    unsigned char utf8_max_ = 0xBF;
    bool csi_first_ = false;
    bool csi_ = false;
    std::array<char, 8> escape_payload_{};
    std::size_t escape_size_ = 0;
    std::size_t paste_prefix_ = 0;
    std::size_t paste_trailer_ = 0;
    bool paste_active_ = false;
    unsigned mouse_remaining_ = 0;
    bool english_notice_shown_ = false;
    std::optional<Clock::time_point> last_confirm_;
    std::optional<Clock::time_point> last_reset_key_;
    std::array<std::optional<Clock::time_point>,5> last_teach_key_{};
};

class KeyboardInput {
public:
    explicit KeyboardInput(int fd);
    ~KeyboardInput();
    KeyboardInput(const KeyboardInput&) = delete;
    KeyboardInput& operator=(const KeyboardInput&) = delete;

    [[nodiscard]] OperatorEvents poll(KeyParser::Clock::time_point now);
    void restore() noexcept;

private:
    int fd_;
    int saved_flags_;
    termios saved_terminal_{};
    bool active_ = false;
    KeyParser parser_;
};

}  // namespace raven_control::input
