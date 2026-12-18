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

/// Which source feeds the map now. Each new source starts a new generation: a twin computed for
/// an older generation shows a map that is gone, so nobody may show it.
class AppState {
public:
    /// Offline, offline_source names the saved map and no source ever connects.
    explicit AppState(std::optional<std::string> offline_source);

    /// Makes a newly accepted source the current one, ending the generation before it.
    void begin_source(std::string name);
    /// Records that the current source went away; its name stays for the status.
    void end_source();

    /// Returns the current generation, read before computing a twin.
    std::uint64_t generation() const;
    /// Returns true if a twin computed in this generation still shows the current map.
    bool is_current(std::uint64_t computed_in_generation) const;

    /// Returns the mode, the source's name, and whether it is connected.
    SourceStatus status() const;

private:
    mutable std::mutex mutex_;
    SourceStatus status_;
    std::uint64_t generation_ = 0;
};

}  // namespace vcortex
