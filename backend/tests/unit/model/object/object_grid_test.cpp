#include <doctest/doctest.h>

#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "vcortex/model/geometry/grids.hpp"
#include "vcortex/model/object/grid.hpp"

namespace vcortex {
namespace {

LidarPoint point_at(float x, float y) {
    LidarPoint point;
    point.position = {x, y, 0.5F};
    return point;
}

}  // namespace

TEST_CASE("points 50 m apart fit in the object grid") {
    const ObjectGrid grid =
        build_object_grid({point_at(0, 0), point_at(50, 50)}, Plane{}, 0.05, 3, 1);

    CHECK(grid.width > 1000);
}

TEST_CASE("points 150 m apart are too wide for the object grid") {
    CHECK_THROWS_AS(build_object_grid({point_at(0, 0), point_at(150, 150)}, Plane{}, 0.05, 3, 1),
                    std::runtime_error);
}

TEST_CASE("a corner cell has 2 neighbours and a middle cell 4, up and down before sideways") {
    // 4 columns x 3 rows: index 0 is the corner, index 5 is row 1, column 1
    ObjectGrid grid;
    grid.width = 4;
    grid.height = 3;
    const NeighbourIndices corner = get_neighbour_indices(grid, 0);
    const NeighbourIndices middle = get_neighbour_indices(grid, 5);

    CHECK(std::vector<std::size_t>(corner.begin(), corner.end()) == std::vector<std::size_t>{4, 1});
    CHECK(std::vector<std::size_t>(middle.begin(), middle.end()) ==
          std::vector<std::size_t>{9, 1, 6, 4});
}

TEST_CASE(
    "a dot grown by a one-cell square is a 3 x 3 block, and shrinking it gives the dot back") {
    ObjectGrid grid;
    grid.width = 5;
    grid.height = 5;
    std::vector<std::uint8_t> dot(25, 0);
    dot[at(grid, 2, 2)] = 1;

    const std::vector<std::uint8_t> block = grow(dot, grid, square(1));

    CHECK(std::count(block.begin(), block.end(), 1) == 9);
    CHECK(block[at(grid, 1, 1)] == 1);
    CHECK(block[at(grid, 3, 3)] == 1);
    CHECK(block[at(grid, 0, 2)] == 0);
    CHECK(shrink(block, grid, square(1)) == dot);
}

TEST_CASE("a full grid keeps its edge cells when shrunk: past the edge is not empty") {
    ObjectGrid grid;
    grid.width = 3;
    grid.height = 3;
    const std::vector<std::uint8_t> full(9, 1);

    CHECK(shrink(full, grid, square(1)) == full);
}

}  // namespace vcortex
