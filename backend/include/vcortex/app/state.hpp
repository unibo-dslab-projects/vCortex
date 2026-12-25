#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

namespace vcortex {

struct SourceStatus {
    bool is_offline = false;
    std::string name;  // the saved map's file offline, the name the source gave live
    bool is_connected = false;
};

/// Each new source gets the next source number: a twin computed for an older one shows a map that
/// is gone, so nobody may show it.
class AppState {
public:
    /// offline_source names the saved map; without it, the app is live.
    explicit AppState(std::optional<std::string> offline_source);

    void begin_source(std::string name);
    /// The name stays for the status.
    void end_source();

    /// Read it before computing a twin.
    std::uint64_t source_number() const;
    bool is_current(std::uint64_t computed_for_source_number) const;

    SourceStatus status() const;

private:
    mutable std::mutex mutex_;
    SourceStatus status_;
    std::uint64_t source_number_ = 0;
};

}  // namespace vcortex
