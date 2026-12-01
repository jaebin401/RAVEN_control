#pragma once
#include "raven_control/teach/point_recorder.hpp"
#include "raven_control/safety/path_checker.hpp"
#include <memory>
#include <string>
namespace raven_control::teach {
struct SaveResult {PointClip clip;bool success=false,cancelled=false,validation_failed=false;std::array<char,1024> path{};const char* error=nullptr;};
class ClipStorage {
public:
    // Failure injection is supplied only by tests; production uses None.
    enum class Failure {None,Write,Sync,Close,Readback,Publish,DirectorySync,SlowWrite};
    ClipStorage(const config::PositionSetup& setup,std::string directory,Failure failure=Failure::None);
    ~ClipStorage();
    [[nodiscard]] bool save(const PointClip& clip) noexcept;
    [[nodiscard]] std::optional<SaveResult> take() noexcept;
    void cancel() noexcept;
    [[nodiscard]] bool busy() const noexcept;
private:
    struct Shared;std::shared_ptr<Shared> shared_;
};
}
