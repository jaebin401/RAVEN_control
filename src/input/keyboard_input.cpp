#include "raven_control/input/keyboard_input.hpp"

#include <array>
#include <cerrno>
#include <fcntl.h>
#include <stdexcept>
#include <system_error>
#include <unistd.h>

namespace raven_control::input {
namespace {

constexpr auto escape_timeout = std::chrono::milliseconds{50};
constexpr auto sequence_timeout = std::chrono::milliseconds{100};

std::system_error inputError(const char* message)
{
    return std::system_error(errno, std::generic_category(), message);
}

}  // namespace

bool KeyParser::markPress(std::optional<Clock::time_point>& previous, Clock::time_point now,
                          Clock::duration gap)
{
    const bool fresh = !previous || now - *previous >= gap;
    previous = now;
    return fresh;
}

void KeyParser::ignoreText(OperatorEvents& events)
{
    if (!english_notice_shown_) {
        events.english_keyboard_notice = true;
        english_notice_shown_ = true;
    }
}

void KeyParser::discardUntilQuiet(Clock::time_point now) noexcept
{
    state_ = State::Discard;
    deadline_ = now + quiet_time;
    utf8_remaining_ = 0;
}

OperatorEvents KeyParser::parse(
    std::string_view bytes, Clock::time_point now, bool input_ended)
{
    OperatorEvents events;
    events.input_ended = input_ended;
    const bool overflow = bytes.size() > max_bytes_per_cycle;
    const bool space = bytes.find(' ') != std::string_view::npos;

    // Track bracketed paste framing even when STOP or overflow would discard
    // the normal parser's input. No part of a paste authorizes a command.
    constexpr std::string_view opener{"\x1b[200~"};
    constexpr std::string_view closer{"\x1b[201~"};
    auto paste_byte = [](std::string_view pattern, std::size_t& index, char byte) {
        if (byte == pattern[index]) {
            if (++index == pattern.size()) {
                index = 0;
                return true;
            }
        } else {
            index = byte == pattern.front() ? 1 : 0;
        }
        return false;
    };
    bool paste_batch = paste_active_;
    for (const auto byte : bytes) {
        if (paste_active_) {
            if (paste_byte(closer, paste_trailer_, byte))
                paste_active_ = false;
        } else if (paste_byte(opener, paste_prefix_, byte)) {
            paste_active_ = paste_batch = true;
            paste_trailer_ = 0;
        }
    }
    if (paste_batch) {
        events.stop = overflow || space;
        if (bytes.find_first_of("Yy") != std::string_view::npos)
            last_confirm_ = now;
        discardUntilQuiet(now);
        return events;
    }
    if (overflow || space) {
        events.stop = true;
        if (bytes.find_first_of("Yy") != std::string_view::npos)
            last_confirm_ = now;
        // On overflow, or when interrupting an incomplete sequence, swallow
        // the remaining bytes until the input stream has been quiet.
        if (overflow || state_ != State::Normal ||
            bytes.find('\x1b') != std::string_view::npos) {
            discardUntilQuiet(now);
        }
        return events;
    }

    if (state_ == State::Discard) {
        if (bytes.empty() && now >= deadline_)
            state_ = State::Normal;
        else if (!bytes.empty())
            deadline_ = now + quiet_time;
        return events;
    }
    if (state_ != State::Normal && state_ != State::Mouse && now >= deadline_) {
        discardUntilQuiet(now);
        return events;
    }

    for (const unsigned char byte : bytes) {
        if (state_ == State::Discard)
            break;
        if (state_ == State::Escape) {
            if (byte == '[' || byte == 'O') {
                state_ = State::EscapeSequence;
                csi_first_ = csi_ = byte == '[';
                escape_size_ = 0;
                deadline_ = now + sequence_timeout;
            } else {
                discardUntilQuiet(now);
            }
            continue;
        }
        if (state_ == State::Mouse) {
            if (--mouse_remaining_ == 0)
                state_ = State::Normal;
            continue;
        }
        if (state_ == State::EscapeSequence) {
            // CSI and SS3 may contain parameter/intermediate bytes before
            // the final ASCII byte. A malformed sequence is discarded as a burst.
            const bool console_prefix = csi_first_ && byte == '[';
            csi_first_ = false;
            if (console_prefix)
                continue;  // Older Linux consoles use ESC [[ followed by a final byte.
            if (byte >= 0x40 && byte <= 0x7E) {
                const std::string_view payload(escape_payload_.data(), escape_size_);
                if (csi_ && payload.empty() && byte == 'M') {
                    state_ = State::Mouse;
                    mouse_remaining_ = 3;
                } else {
                    state_ = State::Normal;
                }
            } else if (byte < 0x20 || byte > 0x3F) {
                discardUntilQuiet(now);
            } else if (escape_size_ < escape_payload_.size()) {
                escape_payload_[escape_size_++] = byte;
            }
            continue;
        }
        if (state_ == State::Utf8) {
            if (byte < utf8_min_ || byte > utf8_max_) {
                discardUntilQuiet(now);
            } else {
                utf8_min_ = 0x80;
                utf8_max_ = 0xBF;
                if (--utf8_remaining_ == 0)
                    state_ = State::Normal;
            }
            continue;
        }
        if (byte == 0x1B) {
            state_ = State::Escape;
            deadline_ = now + escape_timeout;
            continue;
        }
        if (byte >= 0x80) {
            ignoreText(events);
            if (byte >= 0xC2 && byte <= 0xF4) {
                utf8_remaining_ = byte < 0xE0 ? 1 : byte < 0xF0 ? 2 : 3;
                utf8_min_ = byte == 0xE0 ? 0xA0 : byte == 0xF0 ? 0x90 : 0x80;
                utf8_max_ = byte == 0xED ? 0x9F : byte == 0xF4 ? 0x8F : 0xBF;
                state_ = State::Utf8;
                deadline_ = now + sequence_timeout;
            } else {
                discardUntilQuiet(now);
            }
            continue;
        }

        const auto key = static_cast<char>(
            byte >= 'a' && byte <= 'z' ? byte - 'a' + 'A' : byte);
        switch (key) {
        case 'T':
            if(markPress(last_teach_key_[0],now,std::chrono::milliseconds{650}))
                events.commands.push_back(OperatorEvent::Teach);
            break;
        case '\r':
            if(markPress(last_teach_key_[1],now,std::chrono::milliseconds{650}))
                events.commands.push_back(OperatorEvent::AddPoint);
            break;
        case '\n':
            if(markPress(last_teach_key_[1],now,std::chrono::milliseconds{650}))
                events.commands.push_back(OperatorEvent::AddPoint);
            break;
        case 'X':
            if(markPress(last_teach_key_[2],now,std::chrono::milliseconds{650}))
                events.commands.push_back(OperatorEvent::DeletePoint);
            break;
        case 'V':
            if(markPress(last_teach_key_[3],now,std::chrono::milliseconds{650}))
                events.commands.push_back(OperatorEvent::SaveClip);
            break;
        case 'Z':
            if(markPress(last_teach_key_[4],now,std::chrono::milliseconds{650}))
                events.commands.push_back(OperatorEvent::DiscardClip);
            break;
        case 'H': events.commands.push_back(OperatorEvent::Home); break;
        case '4': events.commands.push_back(OperatorEvent::Script); break;
        case '5': events.commands.push_back(OperatorEvent::Playback); break;
        case '6': events.commands.push_back(OperatorEvent::Jog); break;
        case 'W': events.commands.push_back(OperatorEvent::J0Plus); break;
        case 'S': events.commands.push_back(OperatorEvent::J0Minus); break;
        case 'E': events.commands.push_back(OperatorEvent::J1Minus); break;
        case 'D': events.commands.push_back(OperatorEvent::J1Plus); break;
        case 'R': events.commands.push_back(OperatorEvent::J2Plus); break;
        case 'F': events.commands.push_back(OperatorEvent::J2Minus); break;
        case '3':
            events.commands.push_back(OperatorEvent::Position);
            break;
        case '2':
            events.commands.push_back(OperatorEvent::Float);
            break;
        case '1':
            events.commands.push_back(OperatorEvent::Off);
            break;
        case 'C':
            if (markPress(last_reset_key_, now, reset_key_repeat_gap))
                events.commands.push_back(OperatorEvent::ResetFault);
            break;
        case 'Y':
            if (markPress(last_confirm_, now, confirm_gap))
                events.commands.push_back(OperatorEvent::Confirm);
            break;
        case 'Q':
            events.commands.push_back(OperatorEvent::Quit);
            break;
        default:
            if (std::string_view{"34567WSEDRFTXVZHB\r\n"}.find(key) !=
                std::string_view::npos) {
                events.commands.push_back(OperatorEvent::Unavailable);
            } else {
                ignoreText(events);
            }
            break;
        }
    }
    return events;
}

KeyboardInput::KeyboardInput(int fd) : fd_(fd), saved_flags_(-1)
{
    if (::isatty(fd_) != 1)
        throw std::invalid_argument("터미널 입력이 필요합니다.");
    if (::tcgetattr(fd_, &saved_terminal_) < 0)
        throw inputError("Cannot read terminal settings");
    saved_flags_ = ::fcntl(fd_, F_GETFL);
    if (saved_flags_ < 0)
        throw inputError("Cannot read input flags");

    const auto disabled = ::fpathconf(fd_, _PC_VDISABLE);
    if (disabled < 0)
        throw std::runtime_error("Cannot determine terminal control key disable value");

    auto settings = saved_terminal_;
    settings.c_cc[VSUSP] = static_cast<cc_t>(disabled);
    settings.c_cc[VQUIT] = static_cast<cc_t>(disabled);
#ifdef VDSUSP
    settings.c_cc[VDSUSP] = static_cast<cc_t>(disabled);
#endif
    settings.c_lflag &= ~(ICANON | ECHO | IEXTEN);
    settings.c_lflag |= ISIG;
    settings.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR | IGNCR | ISTRIP | PARMRK);
    settings.c_cc[VMIN] = 1;
    settings.c_cc[VTIME] = 0;
    if (::tcsetattr(fd_, TCSANOW, &settings) < 0)
        throw inputError("Cannot set terminal input mode");

    active_ = true;
    if (::fcntl(fd_, F_SETFL, saved_flags_ | O_NONBLOCK) < 0) {
        const auto error = inputError("Cannot make input nonblocking");
        restore();
        throw error;
    }
}

KeyboardInput::~KeyboardInput()
{
    restore();
}

OperatorEvents KeyboardInput::poll(KeyParser::Clock::time_point now)
{
    std::array<char, KeyParser::max_bytes_per_cycle + 1> bytes{};
    std::size_t count = 0;
    bool ended = false;
    while (count < bytes.size()) {
        const auto read_count = ::read(fd_, bytes.data() + count, bytes.size() - count);
        if (read_count > 0) {
            count += static_cast<std::size_t>(read_count);
            continue;
        }
        ended = read_count == 0 ||
            (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR);
        break;
    }
    return parser_.parse(std::string_view(bytes.data(), count), now, ended);
}

void KeyboardInput::restore() noexcept
{
    if (!active_)
        return;
    active_ = false;
    (void)::tcsetattr(fd_, TCSANOW, &saved_terminal_);
    (void)::fcntl(fd_, F_SETFL, saved_flags_);
}

}  // namespace raven_control::input
