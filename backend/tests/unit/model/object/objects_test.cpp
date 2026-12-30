#include <doctest/doctest.h>

#include <cmath>
#include <vector>

#include "shipped_settings.hpp"
#include "vcortex/model/object/objects.hpp"

namespace vcortex {
namespace {

constexpr double kCellMetres = 0.05;  // objects.cell
constexpr float kPointSpacingMetres = 0.025F;

/// Points 2.5 cm apart over the rectangle from (x0, y0) to (x1, y1), one layer per height.
void add_block(std::vector<LidarPoint>& points, float x0, float y0, float x1, float y1,
               const std::vector<float>& heights_metres) {
    const auto columns = static_cast<int>(std::lround((x1 - x0) / kPointSpacingMetres));
    const auto rows = static_cast<int>(std::lround((y1 - y0) / kPointSpacingMetres));
    for (const float height_metres : heights_metres) {
        for (int column = 0; column < columns; ++column) {
            for (int row = 0; row < rows; ++row) {
                LidarPoint point;
                point.position = {x0 + (static_cast<float>(column) + 0.5F) * kPointSpacingMetres,
                                  y0 + (static_cast<float>(row) + 0.5F) * kPointSpacingMetres,
                                  height_metres};
                points.push_back(point);
            }
        }
    }
}

const std::vector<float> kDeskHeights = {0.4F, 0.75F};
const std::vector<float> kShelfHeights = {0.4F, 1.0F, 1.8F};

bool is_near(double value, double expected) { return std::abs(value - expected) <= kCellMetres; }

}  // namespace

TEST_CASE("no furniture points give no objects") {
    CHECK(find_objects({}, Plane{}, test::shipped_settings().objects).empty());
}

TEST_CASE("two desks apart are two objects, ids from west to east") {
    std::vector<LidarPoint> points;
    add_block(points, 3.0F, 0.0F, 3.8F, 0.6F, kDeskHeights);
    add_block(points, 0.0F, 0.0F, 0.8F, 0.6F, kDeskHeights);

    const std::vector<Object> objects =
        find_objects(points, Plane{}, test::shipped_settings().objects);

    REQUIRE(objects.size() == 2);
    CHECK(objects[0].id == "object-1");
    CHECK(objects[1].id == "object-2");
    CHECK(is_near(objects[0].center.x(), 0.4));
    CHECK(is_near(objects[0].center.y(), 0.3));
    CHECK(is_near(objects[0].size.x(), 0.8));
    CHECK(is_near(objects[0].size.y(), 0.6));
    CHECK(objects[0].bottom_height == doctest::Approx(0.4));
    CHECK(objects[0].top_height_seen == doctest::Approx(0.75));
    CHECK(objects[0].num_points == points.size() / 2);
    CHECK(is_near(objects[1].center.x(), 3.4));
}

TEST_CASE("a desk on a tilted floor gets its heights above the floor under it") {
    // the floor rises 5 cm per metre eastwards, so the desk's map z grows by 4 cm across it
    const Plane tilted_floor{0.05, 0.0, 0.0};
    std::vector<LidarPoint> points;
    add_block(points, 2.0F, 0.0F, 2.8F, 0.6F, kDeskHeights);
    for (LidarPoint& point : points) {
        point.position.z() += static_cast<float>(tilted_floor.a * point.position.x());
    }

    const std::vector<Object> objects =
        find_objects(points, tilted_floor, test::shipped_settings().objects);

    REQUIRE(objects.size() == 1);
    CHECK(objects[0].bottom_height == doctest::Approx(0.4));
    CHECK(objects[0].top_height_seen == doctest::Approx(0.75));
}

TEST_CASE("a speck with fewer than cluster_min_points points is not an object") {
    std::vector<LidarPoint> points;
    add_block(points, 0.0F, 0.0F, 0.8F, 0.6F, kDeskHeights);
    add_block(points, 2.0F, 2.0F, 2.05F, 2.05F, {0.5F});  // 4 points

    CHECK(find_objects(points, Plane{}, test::shipped_settings().objects).size() == 1);
}

TEST_CASE("a desk seen with a 10 cm gap is still one object") {
    std::vector<LidarPoint> points;
    add_block(points, 0.0F, 0.0F, 0.4F, 0.6F, kDeskHeights);
    add_block(points, 0.5F, 0.0F, 0.9F, 0.6F, kDeskHeights);

    const std::vector<Object> objects =
        find_objects(points, Plane{}, test::shipped_settings().objects);

    REQUIRE(objects.size() == 1);
    CHECK(is_near(objects[0].size.x(), 0.9));
}

TEST_CASE("two desks joined by a thin bridge are cut into two objects") {
    std::vector<LidarPoint> points;
    add_block(points, 0.0F, 0.0F, 0.8F, 0.6F, kDeskHeights);
    add_block(points, 0.8F, 0.275F, 1.4F, 0.325F, kDeskHeights);  // 5 cm wide, 60 cm long
    add_block(points, 1.4F, 0.0F, 2.2F, 0.6F, kDeskHeights);

    CHECK(find_objects(points, Plane{}, test::shipped_settings().objects).size() == 2);
}

TEST_CASE("a desk against a shelf is one object, even where the height jumps") {
    std::vector<LidarPoint> points;
    add_block(points, 0.0F, 0.0F, 0.8F, 0.6F, kDeskHeights);
    add_block(points, 0.8F, 0.0F, 1.2F, 0.6F, kShelfHeights);

    CHECK(find_objects(points, Plane{}, test::shipped_settings().objects).size() == 1);
}

}  // namespace vcortex
