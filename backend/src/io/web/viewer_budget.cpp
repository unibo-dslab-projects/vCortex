#include "vcortex/io/web/viewer_budget.hpp"

namespace vcortex {

namespace {

// over this many delta bytes in one window a viewer counts as slow
constexpr std::size_t kBudgetBytesPerWindow = std::size_t{8} * 1024 * 1024;
constexpr auto kWindow = std::chrono::seconds(1);

// catch-ups average at most the budget, however large the map
ViewerBudget::Clock::time_point when_sent_at_budget(ViewerBudget::Clock::time_point now,
                                                    std::size_t frame_bytes) {
    const std::chrono::duration<double> transfer_time(static_cast<double>(frame_bytes) /
                                                      static_cast<double>(kBudgetBytesPerWindow));
    return now + std::chrono::duration_cast<ViewerBudget::Clock::duration>(transfer_time);
}

}  // namespace

ViewerBudget::ViewerBudget(Clock::time_point joined_at)
    : window_start_(joined_at), next_full_map_allowed_(joined_at) {}

DeltaAction ViewerBudget::on_delta(Clock::time_point now, std::size_t delta_frame_bytes) {
    if (now - window_start_ >= kWindow) {
        window_start_ = now;
        delta_bytes_sent_ = 0;
    }

    if (needs_full_map_) {
        const bool can_catch_up = delta_bytes_sent_ == 0 && now >= next_full_map_allowed_;
        return can_catch_up ? DeltaAction::SendFullMap : DeltaAction::Skip;
    }

    if (delta_bytes_sent_ + delta_frame_bytes > kBudgetBytesPerWindow) {
        needs_full_map_ = true;
        return DeltaAction::Skip;
    }

    delta_bytes_sent_ += delta_frame_bytes;
    return DeltaAction::SendDelta;
}

void ViewerBudget::on_full_map(Clock::time_point now, std::size_t map_frame_bytes) {
    needs_full_map_ = false;
    next_full_map_allowed_ = when_sent_at_budget(now, map_frame_bytes);
}

}  // namespace vcortex
