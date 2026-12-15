#include <doctest/doctest.h>

#include <cmath>
#include <stdexcept>
#include <vector>

#include "vcortex/model/floor/floor.hpp"

namespace vcortex {
namespace {

// 5 cm spacing puts 100 points in each 0.5 m floor tile, well over the 30 a tile needs
constexpr double kSpacingMetres = 0.05;
// find_floor moves the plane to the middle of a 1 cm histogram bin
constexpr double kHeightToleranceMetres = 0.01;
constexpr double kSlopeTolerance = 1e-3;

/// Points every 5 cm over x in [0, width) and y in [0, depth), lying on the plane.
// integer steps, so no rounding drift moves a point into the next tile
std::vector<LidarPoint> points_on(const Plane& plane, double width_metres, double depth_metres) {
    std::vector<LidarPoint> points;
    const auto columns = static_cast<int>(std::lround(width_metres / kSpacingMetres));
    const auto rows = static_cast<int>(std::lround(depth_metres / kSpacingMetres));
    for (int column = 0; column < columns; ++column) {
        for (int row = 0; row < rows; ++row) {
            const double x = column * kSpacingMetres;
            const double y = row * kSpacingMetres;
            LidarPoint point;
            point.position =
                Eigen::Vector3d(x, y, plane.a * x + plane.b * y + plane.c).cast<float>();
            points.push_back(point);
        }
    }
    return points;
}

}  // namespace

TEST_CASE("a tilted floor is found with its slope and height") {
    const Plane tilted{0.02, 0.01, 0.10};

    const Plane found = find_floor(points_on(tilted, 3.0, 3.0));

    CHECK(std::abs(found.a - tilted.a) <= kSlopeTolerance);
    CHECK(std::abs(found.b - tilted.b) <= kSlopeTolerance);
    CHECK(std::abs(found.c - tilted.c) <= kHeightToleranceMetres);
}

TEST_CASE("a desk top that hides the floor under it does not lift the floor") {
    // 5 x 5 m floor at z = 0; a 1 x 1 m corner shows only a desk top at 0.75 m, which would tilt
    // the fit if its tiles kept their vote
    std::vector<LidarPoint> points;
    for (const LidarPoint& point : points_on(Plane{}, 5.0, 5.0)) {
        const bool is_under_desk = point.position.x() < 1.0F && point.position.y() < 1.0F;
        LidarPoint seen = point;
        if (is_under_desk) seen.position.z() = 0.75F;
        points.push_back(seen);
    }

    const Plane found = find_floor(points);

    CHECK(std::abs(found.a) <= kSlopeTolerance);
    CHECK(std::abs(found.b) <= kSlopeTolerance);
    CHECK(std::abs(found.c) <= kHeightToleranceMetres);
}

TEST_CASE("no floor is found without enough points spread over the floor") {
    const std::vector<LidarPoint> one_tile_of_points = points_on(Plane{}, 0.5, 0.5);
    // one row of tiles: every tile centre on one line, so the tilt across it is unknown
    const std::vector<LidarPoint> one_row_of_tiles = points_on(Plane{}, 3.0, 0.5);

    CHECK_THROWS_AS(find_floor({}), std::runtime_error);
    CHECK_THROWS_AS(find_floor(one_tile_of_points), std::runtime_error);
    CHECK_THROWS_AS(find_floor(one_row_of_tiles), std::runtime_error);
}

}  // namespace vcortex
