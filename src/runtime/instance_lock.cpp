#include "raven_control/runtime/instance_lock.hpp"

#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <stdexcept>
#include <sys/file.h>
#include <sys/stat.h>
#include <system_error>
#include <unistd.h>

namespace raven_control::runtime {

bool validCanDeviceName(std::string_view name) noexcept
{
    return !name.empty() && name.size() < 16 &&
        std::all_of(name.begin(), name.end(), [](char c) {
            return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.';
        });
}

InstanceLock::InstanceLock(const std::string& device, const std::string& directory)
    : fd_(-1)
{
    if (!validCanDeviceName(device))
        throw std::invalid_argument("Invalid CAN device name");

    const auto path = directory + "/raven_main." + device + ".lock";
    fd_ = ::open(path.c_str(), O_RDONLY | O_CREAT | O_CLOEXEC | O_NOFOLLOW | O_NONBLOCK,
                 0600);
    if (fd_ < 0)
        throw std::system_error(errno, std::generic_category(), "Cannot open " + path);

    struct stat status{};
    if (::fstat(fd_, &status) < 0 || !S_ISREG(status.st_mode) ||
        status.st_uid != ::geteuid() || status.st_nlink != 1) {
        (void)::close(fd_);
        throw std::runtime_error("Unexpected lock file type or owner: " + path);
    }
    if (::flock(fd_, LOCK_EX | LOCK_NB) < 0) {
        const int reason = errno;
        (void)::close(fd_);
        throw std::system_error(reason, std::generic_category(), "Cannot lock " + path);
    }
}

InstanceLock::~InstanceLock()
{
    // Close releases the lock. The file is retained to avoid split locks.
    (void)::close(fd_);
}

}  // namespace raven_control::runtime
