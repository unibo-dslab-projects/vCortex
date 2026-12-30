#include <doctest/doctest.h>

#include <cstdint>
#include <queue>
#include <vector>

#include <Eigen/Core>

#include "vcortex/model/geometry/grids.hpp"

namespace vcortex {
namespace {

/// 10 x 5 cells of 0.5 m, cell (0, 0) starting at (-1, -1).
GridShape small_grid() {
    GridShape grid;
    grid.cell = 0.5;
    grid.origin = {-1.0, -1.0};
    grid.width = 10;
    grid.height = 5;
    return grid;
}

}  // namespace

TEST_CASE("cells are found row by row, and only inside the grid") {
    const GridShape grid = small_grid();

    CHECK(is_in_grid(grid, 0, 0));
    CHECK(is_in_grid(grid, 9, 4));
    CHECK_FALSE(is_in_grid(grid, 10, 0));
    CHECK_FALSE(is_in_grid(grid, 0, 5));
    CHECK_FALSE(is_in_grid(grid, -1, 0));
    CHECK(at(grid, 3, 2) == 23);
}

TEST_CASE("a position gives the cell that holds it, also outside the grid") {
    const GridShape grid = small_grid();

    CHECK(cell_from_position(grid, 0.2, -0.9) == Eigen::Vector2i(2, 0));
    // left of the origin floors to -1, not 0
    CHECK(cell_from_position(grid, -1.2, 0.0) == Eigen::Vector2i(-1, 2));
}

TEST_CASE("a cell past either end is clamped to the edge, and one inside stays") {
    const GridShape grid = small_grid();

    CHECK(clamp_to_grid(grid, {3, 2}) == Eigen::Vector2i(3, 2));
    CHECK(clamp_to_grid(grid, {10, 5}) == Eigen::Vector2i(9, 4));
    CHECK(clamp_to_grid(grid, {-1, -1}) == Eigen::Vector2i(0, 0));
}

TEST_CASE("a length counts its nearest whole number of cells, never less than one") {
    CHECK(num_cells_in_len(1.0, 0.25) == 4);
    CHECK(num_cells_in_len(0.6, 0.25) == 2);
    CHECK(num_cells_in_len(0.0, 0.25) == 1);
}

TEST_CASE("a disk holds the cells within its radius, a square every cell up to it") {
    CHECK(disk(0.0) == std::vector<Eigen::Vector2i>{{0, 0}});
    CHECK(disk(1.0).size() == 5);  // the cell and its 4 side neighbours
    CHECK(disk(1.5).size() == 9);  // corners at 1.41 join
    CHECK(disk(2.0).size() == 13);
    CHECK(square(0) == std::vector<Eigen::Vector2i>{{0, 0}});
    CHECK(square(2).size() == 25);
}

TEST_CASE("invert swaps marked and unmarked cells") {
    CHECK(invert(std::vector<std::uint8_t>{0, 1, 2}) == std::vector<std::uint8_t>{1, 0, 0});
}

TEST_CASE("closing fills a one-cell hole and does not grow the outer edge") {
    GridShape grid;
    grid.width = 7;
    grid.height = 7;
    // a 3 x 3 block in the middle with a hole in its centre
    std::vector<std::uint32_t> ring(49, 0);
    for (int y = 2; y <= 4; ++y) {
        for (int x = 2; x <= 4; ++x) ring[at(grid, x, y)] = 1;
    }
    ring[at(grid, 3, 3)] = 0;

    const std::vector<std::uint32_t> closed = close_holes(ring, grid);

    CHECK(closed[at(grid, 3, 3)] == 1);
    CHECK(closed[at(grid, 2, 2)] == 1);
    CHECK(closed[at(grid, 1, 3)] == 0);
    CHECK(closed[at(grid, 1, 1)] == 0);
}

TEST_CASE("labels spread around blocked cells, and a tie goes to the label queued first") {
    GridShape grid;
    grid.width = 4;
    grid.height = 3;
    // 9 is blocked; the 3 cells on the diagonal between 1 and 2 are 2 steps from both
    std::vector<int> labels = {
        1, 0, 0, 9,  //
        0, 0, 0, 9,  //
        0, 0, 2, 0,  //
    };
    const std::vector<int> spread_labels = {
        1, 1, 1, 9,  //
        1, 1, 2, 9,  //
        1, 2, 2, 2,  //
    };
    std::queue<std::size_t> to_visit;
    to_visit.push(at(grid, 0, 0));
    to_visit.push(at(grid, 2, 2));

    bfs(grid, to_visit, [&](std::size_t from, std::size_t to) {
        if (labels[to] != 0) return false;
        labels[to] = labels[from];
        return true;
    });

    CHECK(labels == spread_labels);
}

}  // namespace vcortex
