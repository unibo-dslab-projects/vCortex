#pragma once

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>

namespace vcortex {

/// Where the map comes from, as the status shows it.
struct SourceStatus {
    bool is_offline = false;
    std::string name;  // the saved map's file offline, the name the source gave live
    bool is_connected = false;
};

/// Which source feeds the map now. Each new source gets the next source number: a twin computed
/// for an older source number shows a map that is gone, so nobody may show it.
class AppState {
public:
    /// Offline, offline_source names the saved map and no source ever connects.
    explicit AppState(std::optional<std::string> offline_source);

    /// Makes a newly accepted source the current one, under the next source number.
    void begin_source(std::string name);
    /// Records that the current source went away; its name stays for the status.
    void end_source();

    /// Returns the current source number, read before computing a twin.
    std::uint64_t source_number() const;
    /// Returns true if a twin computed for this source number still shows the current map.
    bool is_current(std::uint64_t computed_for_source_number) const;

    /// Returns the mode, the source's name, and whether it is connected.
    SourceStatus status() const;

private:
    mutable std::mutex mutex_;
    SourceStatus status_;
    std::uint64_t source_number_ = 0;
};

}  // namespace vcortex
