#include <doctest/doctest.h>

#include <cstdint>
#include <optional>
#include <vector>

#include "vcortex/app/store.hpp"

namespace vcortex {
namespace {

// two points 1 m apart, so they fall in different voxels
const std::vector<LidarPoint> kTwoPoints = {{{0.0F, 0.0F, 0.0F}}, {{1.0F, 0.0F, 0.0F}}};
const std::vector<Pose> kOnePose = {Pose{}};

}  // namespace

TEST_CASE("a new run clears the old map and trajectory") {
    MapStore store;
    store.put_map(1, 0, kTwoPoints);
    store.put_poses(1, kOnePose);

    store.put_map(2, 0, {{{5.0F, 0.0F, 0.0F}}});

    const StoreStatus status = store.status();
    CHECK(status.run_id == 2U);
    CHECK(status.points == 1);
    const std::optional<Survey> survey = store.peek();
    REQUIRE(survey.has_value());
    CHECK(survey->trajectory.empty());
}

TEST_CASE("a change with a gap in its number is refused, the next one is stored") {
    MapStore store;
    store.put_map(1, 5, kTwoPoints);

    CHECK_FALSE(store.put_delta(1, 7, {{{2.0F, 0.0F, 0.0F}}}).has_value());
    CHECK(store.status().points == 2);

    const auto indices = store.put_delta(1, 6, {{{2.0F, 0.0F, 0.0F}}, {{0.0F, 0.0F, 0.0F}}});
    REQUIRE(indices.has_value());
    CHECK(*indices == std::vector<std::uint32_t>{2, 0});  // new voxel at the end, old one in place
}

TEST_CASE("positions sent before the first map are dropped") {
    MapStore store;

    store.put_poses(1, kOnePose);
    store.put_map(1, 0, kTwoPoints);

    const std::optional<Survey> survey = store.peek();
    REQUIRE(survey.has_value());
    CHECK(survey->trajectory.empty());
}

}  // namespace vcortex
