#include <doctest/doctest.h>

#include <stdexcept>
#include <vector>

#include "vcortex/geometry/grids.hpp"
#include "vcortex/model/object/grid.hpp"

namespace vcortex {
namespace {

LidarPoint point_at(float x, float y) {
    LidarPoint point;
    point.position = {x, y, 0.5F};
    return point;
}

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

}  // namespace
}  // namespace vcortex
