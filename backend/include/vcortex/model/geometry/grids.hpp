#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <queue>
#include <vector>

#include <Eigen/Core>

namespace vcortex {

struct GridShape {
    double cell = 0.0;  // metres
    // lower-left corner of cell (0, 0)
    Eigen::Vector2d origin = Eigen::Vector2d::Zero();
    int width = 0, height = 0;  // int, not size_t: neighbour walks step by -1
};

/// Most cells one grid may hold: 2048 x 2048, a 100 m square at 5 cm. Measured on a floor of
/// desks, an object grid this size takes 2.5 s and 0.1 GB; the cost grows faster than the area.
inline constexpr std::size_t kMaxGridCells = std::size_t{1} << 22;

inline bool is_in_grid(const GridShape& grid, int x, int y) {
    return x >= 0 && x < grid.width && y >= 0 && y < grid.height;
}
/// Index of cell (x, y), column x and row y, in the row-major cell vectors of a grid. The one
/// place the layout is written down, so x and y are never swapped.
inline std::size_t at(const GridShape& grid, int x, int y) {
    return static_cast<std::size_t>(y) * static_cast<std::size_t>(grid.width) +
           static_cast<std::size_t>(x);
}
/// Column x and row y of the cell at index: at undone.
inline Eigen::Vector2i coordinates_of(const GridShape& grid, std::size_t index) {
    const int cell = static_cast<int>(index);
    return {cell % grid.width, cell / grid.width};
}
/// Column x and row y of the cell under position (x, y), in metres. The cell may lie outside the
/// grid: check it with is_in_grid, or move it in with clamp_to_grid, before reading it.
Eigen::Vector2i cell_from_position(const GridShape& grid, double x, double y);
Eigen::Vector2i clamp_to_grid(const GridShape& grid, const Eigen::Vector2i& cell);
/// Offsets from the centre cell, itself included.
std::vector<Eigen::Vector2i> disk(double radius_cells);
/// Offsets from the centre cell, for a side of 2 radius_cells + 1.
std::vector<Eigen::Vector2i> square(int radius_cells);
/// Marks every cell an offset reaches from a marked (non-zero) cell.
template <typename Cell>
std::vector<Cell> grow(const std::vector<Cell>& marked_cells, const GridShape& grid,
                       const std::vector<Eigen::Vector2i>& offsets) {
    std::vector<Cell> grown_cells(marked_cells.size(), 0);
    for (int y = 0; y < grid.height; ++y) {
        for (int x = 0; x < grid.width; ++x) {
            if (marked_cells[at(grid, x, y)] == 0) continue;
            for (const Eigen::Vector2i& offset : offsets) {
                const int neighbour_x = x + offset.x(), neighbour_y = y + offset.y();
                if (is_in_grid(grid, neighbour_x, neighbour_y)) {
                    grown_cells[at(grid, neighbour_x, neighbour_y)] = 1;
                }
            }
        }
    }
    return grown_cells;
}
template <typename Cell>
std::vector<Cell> invert(std::vector<Cell> marked_cells) {
    for (Cell& cell : marked_cells) cell = static_cast<Cell>(cell == 0);
    return marked_cells;
}
/// Cells past the grid edge count as marked. Offsets must be symmetric, as disk and square are.
template <typename Cell>
std::vector<Cell> shrink(const std::vector<Cell>& marked_cells, const GridShape& grid,
                         const std::vector<Eigen::Vector2i>& offsets) {
    return invert(grow(invert(marked_cells), grid, offsets));
}
/// Fills holes one cell wide.
std::vector<std::uint32_t> close_holes(const std::vector<std::uint32_t>& marked_cells,
                                       const GridShape& grid);
/// Rounded, and at least 1.
int num_cells_in_len(double length, double cell);
// an array, not a vector: flood fills ask for every cell's neighbours, and a vector each time cost
// most of their run
struct NeighbourIndices {
    std::array<std::size_t, 4> indices{};
    std::size_t count = 0;
    const std::size_t* begin() const { return indices.data(); }
    const std::size_t* end() const { return indices.data() + count; }
};
/// Cells past the grid edge are left out.
NeighbourIndices get_neighbour_indices(const GridShape& grid, std::size_t index);
/// to_visit holds the start cells, already marked. mark_if_reachable(from, to) must mark cell to
/// when it returns true: a cell left unmarked is queued again without end.
template <typename MarkIfReachable>
void bfs(const GridShape& grid, std::queue<std::size_t> to_visit,
         MarkIfReachable mark_if_reachable) {
    while (!to_visit.empty()) {
        const std::size_t cell = to_visit.front();
        to_visit.pop();
        for (const std::size_t neighbour : get_neighbour_indices(grid, cell)) {
            if (mark_if_reachable(cell, neighbour)) to_visit.push(neighbour);
        }
    }
}

}  // namespace vcortex
