#include <doctest/doctest.h>

#include <chrono>
#include <cstddef>

#include "vcortex/io/web/viewer_budget.hpp"

namespace {

using vcortex::ViewerBudget;
using namespace std::chrono_literals;

const ViewerBudget::Clock::time_point kJoinedAt{};
constexpr std::size_t kMebibyte = std::size_t{1024} * 1024;

}  // namespace

namespace vcortex {

TEST_CASE("a viewer under its budget gets every delta") {
    ViewerBudget budget(kJoinedAt);

    CHECK(budget.on_delta(kJoinedAt, 1000) == DeltaAction::SendDelta);
    CHECK(budget.on_delta(kJoinedAt + 100ms, 1000) == DeltaAction::SendDelta);
}

TEST_CASE("a viewer over 8 MiB in one second skips deltas until the whole map catches it up") {
    ViewerBudget budget(kJoinedAt);

    CHECK(budget.on_delta(kJoinedAt, 5 * kMebibyte) == DeltaAction::SendDelta);
    CHECK(budget.on_delta(kJoinedAt, 5 * kMebibyte) == DeltaAction::Skip);
    // still inside the window that went over
    CHECK(budget.on_delta(kJoinedAt + 500ms, 10) == DeltaAction::Skip);
    CHECK(budget.on_delta(kJoinedAt + 1s, 10) == DeltaAction::SendFullMap);

    budget.on_full_map(kJoinedAt + 1s, kMebibyte);
    CHECK(budget.on_delta(kJoinedAt + 2s, 10) == DeltaAction::SendDelta);
}

TEST_CASE("a whole map larger than the budget only delays the next catch-up") {
    ViewerBudget budget(kJoinedAt);
    budget.on_full_map(kJoinedAt, 16 * kMebibyte);  // 2 s at 8 MiB per second

    CHECK(budget.on_delta(kJoinedAt, 1000) == DeltaAction::SendDelta);
    CHECK(budget.on_delta(kJoinedAt, 8 * kMebibyte) == DeltaAction::Skip);
    CHECK(budget.on_delta(kJoinedAt + 1s, 10) == DeltaAction::Skip);
    CHECK(budget.on_delta(kJoinedAt + 2s, 10) == DeltaAction::SendFullMap);
}

TEST_CASE("each new second starts the byte count again") {
    ViewerBudget budget(kJoinedAt);

    CHECK(budget.on_delta(kJoinedAt, 6 * kMebibyte) == DeltaAction::SendDelta);
    CHECK(budget.on_delta(kJoinedAt + 1s, 6 * kMebibyte) == DeltaAction::SendDelta);
}

}  // namespace vcortex
