#include "raven_control/app/terminal.hpp"

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>
#include <sys/select.h>
#include <unistd.h>

namespace raven_control::app {

volatile std::sig_atomic_t stop_requested = 0;

void handleSignal(int)
{
    stop_requested = 1;
}

TerminalMode::TerminalMode()
{
    if (::tcgetattr(STDIN_FILENO, &original_) != 0) {
        throw std::runtime_error(
            "Cannot read terminal settings: " +
            std::string(std::strerror(errno)));
    }
    enableRaw();
}

TerminalMode::~TerminalMode()
{
    restore();
}

void TerminalMode::enableRaw()
{
    if (raw_enabled_)
        return;

    termios raw = original_;
    ::cfmakeraw(&raw);
    raw.c_lflag |= ISIG;
    raw.c_oflag |= OPOST;
    if (::tcsetattr(STDIN_FILENO, TCSANOW, &raw) != 0) {
        throw std::runtime_error(
            "Cannot enable terminal raw mode: " +
            std::string(std::strerror(errno)));
    }
    raw_enabled_ = true;
}

void TerminalMode::restore() noexcept
{
    if (raw_enabled_) {
        ::tcsetattr(STDIN_FILENO, TCSANOW, &original_);
        raw_enabled_ = false;
    }
}


bool keyAvailable()
{
    timeval timeout{};
    fd_set descriptors;
    FD_ZERO(&descriptors);
    FD_SET(STDIN_FILENO, &descriptors);
    return ::select(
               STDIN_FILENO + 1,
               &descriptors,
               nullptr,
               nullptr,
               &timeout) > 0;
}

std::optional<char> readKey()
{
    char key = '\0';
    const ssize_t count = ::read(STDIN_FILENO, &key, sizeof(key));
    if (count == 1)
        return key;
    return std::nullopt;
}

}  // namespace raven_control::app
