#include <doctest/doctest.h>

#include <cstdint>
#include <optional>

#include "vcortex/app/state.hpp"

namespace vcortex {

TEST_CASE("a twin computed before a new source is no longer current") {
    AppState state(std::nullopt);
    const std::uint64_t before = state.source_number();

    state.begin_source("go2");

    CHECK_FALSE(state.is_current(before));
    CHECK(state.is_current(state.source_number()));
}

TEST_CASE("a new source is connected under the name it gave") {
    AppState state(std::nullopt);

    state.begin_source("go2");

    CHECK_FALSE(state.status().is_offline);
    CHECK(state.status().name == "go2");
    CHECK(state.status().is_connected);
}

TEST_CASE("a source that went away is not connected but keeps its name") {
    AppState state(std::nullopt);
    state.begin_source("go2");

    state.end_source();

    CHECK(state.status().name == "go2");
    CHECK_FALSE(state.status().is_connected);
}

TEST_CASE("offline, the status names the saved map and nothing is connected") {
    const AppState state("office.pcd");

    CHECK(state.status().is_offline);
    CHECK(state.status().name == "office.pcd");
    CHECK_FALSE(state.status().is_connected);
}

}  // namespace vcortex
