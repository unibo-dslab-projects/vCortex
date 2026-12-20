#pragma once

#include <chrono>
#include <cstddef>

namespace vcortex {

/// What a point cloud viewer gets when a new delta arrives.
enum class DeltaAction { SendDelta, Skip, SendFullMap };

/// Keeps one point cloud viewer under a byte budget per second.
/// Crow exposes no send queue, so a viewer that takes more than the budget counts as slow: it
/// skips deltas and later gets the whole map instead, at most at the budget's pace.
class ViewerBudget {
public:
    using Clock = std::chrono::steady_clock;

    /// Starts the first one-second window at joined_at.
    explicit ViewerBudget(Clock::time_point joined_at);

    /// Decides what this viewer gets for a delta of the given size, and counts what it sends.
    /// On SendFullMap the caller sends the whole map, then calls on_full_map.
    DeltaAction on_delta(Clock::time_point now, std::size_t delta_frame_bytes);

    /// Records a whole map sent to this viewer: it is caught up, and the next catch-up waits as
    /// long as this map takes at the budget's pace.
    void on_full_map(Clock::time_point now, std::size_t map_frame_bytes);

private:
    Clock::time_point window_start_;
    std::size_t delta_bytes_sent_ = 0;  // since window_start_
    bool needs_full_map_ = false;       // skipped a delta: only a whole map catches it up
    // a whole map larger than the budget must not read as a slow viewer, so it stays out of
    // delta_bytes_sent_ and only delays the next catch-up
    Clock::time_point next_full_map_allowed_;
};

}  // namespace vcortex
