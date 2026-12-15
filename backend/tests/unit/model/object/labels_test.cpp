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

/// One row of cells, every cell in piece 1; a negative top means the cell holds no point.
ObjectGrid row_with_tops(const std::vector<float>& tops_metres) {
    ObjectGrid grid = grid_of_size(static_cast<int>(tops_metres.size()), 1);
    for (const float top_metres : tops_metres) {
        grid.top_metres.push_back(top_metres);
        grid.point_count.push_back(top_metres < 0.0F ? 0 : 1);
    }
    return grid;
}

constexpr float kNoPoint = -1.0F;
constexpr float kDeskTop = 0.75F;
constexpr float kShelfTop = 1.80F;
constexpr double kHeightStepMetres = 0.10;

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

TEST_CASE("a desk against a shelf splits where the tops jump") {
    const ObjectGrid grid = row_with_tops(
        {kDeskTop, kDeskTop, kDeskTop, kDeskTop, kShelfTop, kShelfTop, kShelfTop, kShelfTop});

    const Labels pieces = split_by_height(grid, Labels(8, 1), kHeightStepMetres, 3);

    CHECK(pieces == Labels{1, 1, 1, 1, 2, 2, 2, 2});
}

TEST_CASE("a region smaller than min_piece_cells joins the neighbour with the closest top") {
    // two noisy cells at 1.2 m sit closer to the desk (0.45 m off) than to the shelf (0.60 m)
    const ObjectGrid grid =
        row_with_tops({kDeskTop, kDeskTop, kDeskTop, 1.2F, 1.2F, kShelfTop, kShelfTop, kShelfTop});

    const Labels pieces = split_by_height(grid, Labels(8, 1), kHeightStepMetres, 3);

    CHECK(pieces[3] == pieces[0]);
    CHECK(pieces[4] == pieces[0]);
    CHECK(pieces[5] != pieces[0]);
    CHECK(pieces[5] == pieces[7]);
}

TEST_CASE("a cell with no point joins the nearest region of its piece") {
    const ObjectGrid grid = row_with_tops(
        {kDeskTop, kDeskTop, kDeskTop, kNoPoint, kNoPoint, kShelfTop, kShelfTop, kShelfTop});

    const Labels pieces = split_by_height(grid, Labels(8, 1), kHeightStepMetres, 1);

    CHECK(pieces[3] == pieces[2]);
    CHECK(pieces[4] == pieces[5]);
    CHECK(pieces[2] != pieces[5]);
}

TEST_CASE("two pieces of the same height that touch stay apart") {
    const ObjectGrid grid = row_with_tops({kDeskTop, kDeskTop, kDeskTop, kDeskTop});

    const Labels pieces = split_by_height(grid, Labels{1, 1, 2, 2}, kHeightStepMetres, 1);

    CHECK(pieces[0] == pieces[1]);
    CHECK(pieces[2] == pieces[3]);
    CHECK(pieces[1] != pieces[2]);
}

}  // namespace vcortex
