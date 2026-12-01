#pragma once

#include <string>
#include <string_view>

namespace raven_control::runtime {

[[nodiscard]] bool validCanDeviceName(std::string_view name) noexcept;

class InstanceLock {
public:
    explicit InstanceLock(const std::string& device, const std::string& directory = "/tmp");
    ~InstanceLock();
    InstanceLock(const InstanceLock&) = delete;
    InstanceLock& operator=(const InstanceLock&) = delete;

private:
    int fd_;
};

}  // namespace raven_control::runtime
