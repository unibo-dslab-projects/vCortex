#include "vcortex/model/geometry/grids.hpp"

#include <algorithm>
#include <cmath>

#include "vcortex/model/geometry/vectors.hpp"

namespace vcortex {

Eigen::Vector2i cell_from_position(const GridShape& grid, double x, double y) {
    return {static_cast<int>(std::floor((x - grid.origin.x()) / grid.cell)),
            static_cast<int>(std::floor((y - grid.origin.y()) / grid.cell))};
}

Eigen::Vector2i clamp_to_grid(const GridShape& grid, const Eigen::Vector2i& cell) {
    return {std::clamp(cell.x(), 0, grid.width - 1), std::clamp(cell.y(), 0, grid.height - 1)};
}

std::vector<Eigen::Vector2i> disk(double radius_cells) {
    const int reach = static_cast<int>(std::floor(radius_cells + kRoundingMargin));
    std::vector<Eigen::Vector2i> out;

    // keeping only the points within the circle
    for (int dy = -reach; dy <= reach; ++dy) {
        for (int dx = -reach; dx <= reach; ++dx) {
            if (dx * dx + dy * dy <= radius_cells * radius_cells + kRoundingMargin)
                out.push_back({dx, dy});
        }
    }

    return out;
}

std::vector<Eigen::Vector2i> square(int radius_cells) {
    std::vector<Eigen::Vector2i> out;
    for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
        for (int dx = -radius_cells; dx <= radius_cells; ++dx) out.push_back({dx, dy});
    }
    return out;
}

std::vector<std::uint32_t> close_holes(const std::vector<std::uint32_t>& marked_cells,
                                       const GridShape& grid) {
    const std::vector<Eigen::Vector2i> one_cell_disk = disk(1.0);
    return shrink(grow(marked_cells, grid, one_cell_disk), grid, one_cell_disk);
}

int num_cells_in_len(double length, double cell) {
    return std::max(1, static_cast<int>(std::lround(length / cell)));
}

NeighbourIndices get_neighbour_indices(const GridShape& grid, std::size_t index) {
    const Eigen::Vector2i cell = coordinates_of(grid, index);
    NeighbourIndices neighbours;
    const int steps[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const auto& step : steps) {
        const int neighbour_row = cell.y() + step[0];
        const int neighbour_column = cell.x() + step[1];
        if (!is_in_grid(grid, neighbour_column, neighbour_row)) continue;
        neighbours.indices[neighbours.count++] = at(grid, neighbour_column, neighbour_row);
    }
    return neighbours;
}

}  // namespace vcortex
