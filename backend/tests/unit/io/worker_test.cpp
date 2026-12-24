#include <doctest/doctest.h>

#include <chrono>
#include <future>
#include <optional>
#include <string>
#include <vector>

#include "floor_drawing.hpp"
#include "shipped_settings.hpp"
#include "vcortex/io/worker.hpp"

namespace {

// a 3.0 x 1.9 m empty room with one pose: small, but enough for a whole model run
std::vector<std::string> empty_room() {
    const std::string wall(30, '#');
    const std::string floor = "#" + std::string(28, '.') + "#";
    std::vector<std::string> rows(20, floor);
    rows.front() = wall;
    rows.back() = wall;
    rows[10][15] = 'P';
    return rows;
}
// finer than the drawing's 2.5 cm spacing, so the store keeps every point
constexpr double kVoxelMetres = 0.001;
// one hour: only the run at start happens during the test
constexpr double kPeriodSeconds = 3600.0;
constexpr auto kRunTimeout = std::chrono::seconds(10);

}  // namespace

namespace vcortex {

TEST_CASE("the last twin is dropped once a new source begins") {
    const test::FloorDrawing drawing = test::read_floor_drawing(empty_room());
    MapStore store;
    store.reset(kVoxelMetres);
    store.put_map(1, 0, drawing.points);
    store.put_poses(1, drawing.poses);
    const CurrentSettings settings{test::shipped_settings()};
    AppState state(std::nullopt);
    std::promise<void> first_run;
    ModelWorker worker(store, settings, state, kPeriodSeconds,
                       [&first_run](const auto&) { first_run.set_value(); });

    worker.start();
    REQUIRE(first_run.get_future().wait_for(kRunTimeout) == std::future_status::ready);
    REQUIRE(worker.latest() != nullptr);

    state.begin_source("go2");

    CHECK(worker.latest() == nullptr);
}

}  // namespace vcortex
