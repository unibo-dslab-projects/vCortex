#include "vcortex/model/grid.hpp"
#include "vcortex/model/geometry/grids.hpp"

#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>

#include <Eigen/Geometry>

namespace vcortex {

Grid build_grid(const std::vector<LidarPoint>& aligned, const Plane& floor, double band_lo,
                double band_hi, double cell, double min_intensity) {
    if (!(cell > 0.0)) {
        throw std::invalid_argument("build_grid: cell must be > 0");
    }
    Grid grid;
    grid.cell = cell;

    std::vector<Eigen::Vector2d> band;
    // sized on the band alone: a stray floor or ceiling point far away must not grow it
    Eigen::AlignedBox2d bounds;
    for (const LidarPoint& p : aligned) {
        const double h = height_above(floor, p);
        if (h >= band_lo && h < band_hi && p.intensity >= min_intensity) {
            band.push_back(p.position.head<2>().cast<double>());
            bounds.extend(band.back());
        }
    }
    if (band.empty()) {
        return grid;
    }

    // snapped to a multiple of cell: the same wall lands in the same cells on every run
    grid.origin = {std::floor(bounds.min().x() / cell) * cell,
                   std::floor(bounds.min().y() / cell) * cell};
    const double w = std::floor((bounds.max().x() - grid.origin.x()) / cell) + 1.0;
    const double h = std::floor((bounds.max().y() - grid.origin.y()) / cell) + 1.0;
    if (w * h > static_cast<double>(kMaxGridCells)) {
        throw std::runtime_error("build_grid: band spans " + std::to_string(bounds.sizes().x()) +
                                 " x " + std::to_string(bounds.sizes().y()) +
                                 " m, too large for one level");
    }
    grid.width = static_cast<int>(w);
    grid.height = static_cast<int>(h);
    const std::size_t cells =
        static_cast<std::size_t>(grid.width) * static_cast<std::size_t>(grid.height);
    grid.num_points_in_cell.assign(cells, 0);
    grid.mean.assign(cells, Eigen::Vector2d::Zero());
    std::vector<std::uint32_t> n(cells, 0);  // the count saturates, the mean must not

    for (const Eigen::Vector2d& v : band) {
        // clamped: rounding can put a point on the edge one cell outside
        const Eigen::Vector2i point_cell =
            clamp_to_grid(grid, cell_from_position(grid, v.x(), v.y()));
        const std::size_t i = at(grid, point_cell.x(), point_cell.y());
        std::uint16_t& count = grid.num_points_in_cell[i];
        // saturate: a wrap to 0 would erase the densest cell
        if (count < std::numeric_limits<std::uint16_t>::max()) {
            ++count;
        }
        grid.mean[i] += v;
        ++n[i];
    }
    for (std::size_t i = 0; i < cells; ++i) {
        if (n[i] > 0) grid.mean[i] /= n[i];
    }
    return grid;
}

std::vector<Eigen::Vector2d> band_cells(const Grid& grid, std::uint16_t min_column) {
    std::vector<Eigen::Vector2d> out;
    for (int iy = 0; iy < grid.height; ++iy) {
        for (int ix = 0; ix < grid.width; ++ix) {
            const std::size_t i = at(grid, ix, iy);
            if (grid.num_points_in_cell[i] >= min_column) {
                out.push_back(grid.mean[i]);
            }
        }
    }
    return out;
}

}  // namespace vcortex
