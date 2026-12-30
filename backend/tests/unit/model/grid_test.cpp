#include <doctest/doctest.h>

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include "floor_drawing.hpp"
#include "vcortex/model/grid.hpp"

namespace vcortex {
namespace {

using test::FloorDrawing;
using test::read_floor_drawing;

// a 2.0 x 1.0 m room: 40 x 20 cells of 5 cm
FloorDrawing small_room() {
    return read_floor_drawing({
        "####################",
        "#........P.........#",
        "#..................#",
        "#..................#",
        "#..................#",
        "#..................#",
        "#..................#",
        "#..................#",
        "#..................#",
        "####################",
    });
}

LidarPoint band_point_at(float x, float y) {
    LidarPoint point;
    point.position = {x, y, 1.0F};
    return point;
}

constexpr double kCellMetres = 0.05;

Grid grid_of(const std::vector<LidarPoint>& points) {
    return build_grid(points, test::kFlatFloor, test::detail::kBandLowMetres,
                      test::detail::kBandHighMetres, kCellMetres);
}

}  // namespace

TEST_CASE("the grid covers the wall band of the room") {
    const Grid grid = small_room().grid;

    CHECK(grid.width == 40);
    CHECK(grid.height == 20);
}

TEST_CASE("a stray floor point far away does not grow the grid") {
    FloorDrawing drawing = small_room();
    LidarPoint stray_floor_point;
    stray_floor_point.position = {150.0F, 0.5F, 0.0F};  // on the floor, 150 m away
    drawing.points.push_back(stray_floor_point);

    const Grid grid = build_grid(drawing.points, test::kFlatFloor, test::detail::kBandLowMetres,
                                 test::detail::kBandHighMetres, test::detail::kGridCellMetres);

    CHECK(grid.width == 40);
    CHECK(grid.height == 20);
}

TEST_CASE("weak returns past the glass do not grow the grid") {
    constexpr float kWallIntensity = 140.0F;
    constexpr float kWeakIntensity = 40.0F;
    constexpr double kMinIntensity = 90.0;
    constexpr float kEastWallInnerFaceMetres = 1.9F;
    constexpr float kPastGlassMetres = 0.10F;
    std::vector<LidarPoint> points;
    for (LidarPoint point : small_room().points) {
        point.intensity = kWallIntensity;
        points.push_back(point);
        if (point.position.x() > kEastWallInnerFaceMetres) {
            point.position.x() += kPastGlassMetres;
            point.intensity = kWeakIntensity;
            points.push_back(point);
        }
    }

    const Grid grid =
        build_grid(points, test::kFlatFloor, test::detail::kBandLowMetres,
                   test::detail::kBandHighMetres, test::detail::kGridCellMetres, kMinIntensity);

    CHECK(grid.width == 40);
}

TEST_CASE("a cell size of zero is refused") {
    CHECK_THROWS_AS(build_grid({band_point_at(0.0F, 0.0F)}, test::kFlatFloor, 0.1, 2.6, 0.0),
                    std::invalid_argument);
}

TEST_CASE("no point in the band gives an empty grid") {
    LidarPoint floor_point;
    floor_point.position = {1.0F, 1.0F, 0.0F};

    const Grid grid = grid_of({floor_point});

    CHECK(grid.width == 0);
    CHECK(grid.height == 0);
}

TEST_CASE("a band wider than one level is refused") {
    CHECK_THROWS_AS(grid_of({band_point_at(0.0F, 0.0F), band_point_at(150.0F, 150.0F)}),
                    std::runtime_error);
}

TEST_CASE("a cell keeps the mean of its points, and its count stops at the uint16 limit") {
    std::vector<LidarPoint> points = {band_point_at(0.01F, 0.02F), band_point_at(0.03F, 0.04F)};
    const std::size_t past_the_limit = std::numeric_limits<std::uint16_t>::max() + 10U;
    for (std::size_t i = 0; i < past_the_limit; ++i) points.push_back(band_point_at(0.02F, 0.03F));

    const Grid grid = grid_of(points);

    REQUIRE(grid.width == 1);
    REQUIRE(grid.height == 1);
    CHECK(grid.num_points_in_cell[0] == std::numeric_limits<std::uint16_t>::max());
    CHECK(grid.mean[0].x() == doctest::Approx(0.02));
    CHECK(grid.mean[0].y() == doctest::Approx(0.03));
}

TEST_CASE("band cells are the means of the cells holding at least min_column points") {
    // one point in the cell at the origin, two in the cell 1 m to the east
    const Grid grid = grid_of(
        {band_point_at(0.01F, 0.01F), band_point_at(1.01F, 0.01F), band_point_at(1.03F, 0.03F)});

    CHECK(band_cells(grid, 1).size() == 2);
    const std::vector<Eigen::Vector2d> dense_cells = band_cells(grid, 2);
    REQUIRE(dense_cells.size() == 1);
    CHECK(dense_cells[0].x() == doctest::Approx(1.02));
    CHECK(dense_cells[0].y() == doctest::Approx(0.02));
}

}  // namespace vcortex
