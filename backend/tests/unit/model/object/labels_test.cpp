#include <doctest/doctest.h>

#include <cstdint>
#include <vector>

#include "vcortex/model/object/labels.hpp"

namespace vcortex {
namespace {

using Labels = std::vector<std::uint32_t>;

ObjectGrid grid_of_size(int width, int height) {
    ObjectGrid grid;
    grid.cell = 0.05;
    grid.width = width;
    grid.height = height;
    return grid;
}

}  // namespace

TEST_CASE("each group of touching cells gets its own label, and a diagonal touch is not enough") {
    // 5 x 3 cells, row 0 first:   ##..#
    //                             ##..#
    //                             ...#.
    const std::vector<std::uint8_t> marked_cells = {
        1, 1, 0, 0, 1,  //
        1, 1, 0, 0, 1,  //
        0, 0, 0, 1, 0,  //
    };

    CHECK(label_objects(grid_of_size(5, 3), marked_cells) == Labels{
                                                                 1,
                                                                 1,
                                                                 0,
                                                                 0,
                                                                 2,  //
                                                                 1,
                                                                 1,
                                                                 0,
                                                                 0,
                                                                 2,  //
                                                                 0,
                                                                 0,
                                                                 0,
                                                                 3,
                                                                 0,  //
                                                             });
}

TEST_CASE("a label spreads to the nearest cells of its own region only") {
    const ObjectGrid grid = grid_of_size(6, 1);

    SUBCASE("two labels share a region: each cell takes the label fewest steps away") {
        CHECK(assign_non_labelled_objects(grid, {1, 0, 0, 0, 0, 2}, {1, 1, 1, 1, 1, 1}) ==
              Labels{1, 1, 1, 2, 2, 2});
    }
    SUBCASE("a region no label reaches gets a new label; cells outside every region stay 0") {
        CHECK(assign_non_labelled_objects(grid, {1, 0, 0, 0, 0, 0}, {1, 1, 1, 2, 2, 0}) ==
              Labels{1, 1, 1, 2, 2, 0});
    }
    SUBCASE("no cells give no labels") {
        CHECK(assign_non_labelled_objects(grid_of_size(0, 0), {}, {}).empty());
    }
}

}  // namespace vcortex
