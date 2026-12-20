#include "vcortex/model/geometry/grids.hpp"

#include <algorithm>
#include <cmath>

namespace vcortex {

namespace {
constexpr double kSlack = 1e-9;
}  // namespace

bool cell_of(const GridShape& g, double x, double y, int& ix, int& iy) {
    ix = static_cast<int>(std::floor((x - g.origin.x()) / g.cell));
    iy = static_cast<int>(std::floor((y - g.origin.y()) / g.cell));
    return is_in_grid(g, ix, iy);
}

std::vector<Eigen::Vector2i> disk(double radius_cells) {
    const int reach = static_cast<int>(std::floor(radius_cells + kSlack));
    std::vector<Eigen::Vector2i> out;

    // keeping only the points within the circle
    for (int dy = -reach; dy <= reach; ++dy) {
        for (int dx = -reach; dx <= reach; ++dx) {
            if (dx * dx + dy * dy <= radius_cells * radius_cells + kSlack) out.push_back({dx, dy});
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

int cell_index(double v, double origin, double cell, int size) {
    // clamp: float rounding can put the max point one cell past the end
    return std::clamp(static_cast<int>(std::floor((v - origin) / cell)), 0, size - 1);
}

int num_cells_in_len(double length, double cell) {
    return std::max(1, static_cast<int>(std::lround(length / cell)));
}

NeighbourIndices get_neighbour_indices(const GridShape& grid, std::size_t index) {
    const int row = static_cast<int>(index) / grid.width;
    const int column = static_cast<int>(index) % grid.width;
    NeighbourIndices neighbours;
    const int steps[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    for (const auto& step : steps) {
        const int neighbour_row = row + step[0];
        const int neighbour_column = column + step[1];
        if (!is_in_grid(grid, neighbour_column, neighbour_row)) continue;
        neighbours.indices[neighbours.count++] = at(grid, neighbour_column, neighbour_row);
    }
    return neighbours;
}

long long doubled_signed_area(const std::vector<Eigen::Vector2i>& polygon) {
    long long doubled_area = 0;
    for (std::size_t index = 0; index < polygon.size(); ++index) {
        const Eigen::Vector2i& current = polygon[index];
        const Eigen::Vector2i& next = polygon[(index + 1) % polygon.size()];
        doubled_area += static_cast<long long>(current.x()) * next.y() -
                        static_cast<long long>(next.x()) * current.y();
    }
    return doubled_area;
}

}  // namespace vcortex
