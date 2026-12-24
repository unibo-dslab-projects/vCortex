#pragma once

#include <cstdint>
#include <vector>

#include "vcortex/entities/lidar_point.hpp"
#include "vcortex/model/floor/floor.hpp"
#include "vcortex/model/geometry/grids.hpp"

namespace vcortex {

/// Top view of the band points: how many fall in each square cell, and where on average.
// built twice per run (raw for dominant_yaw, then aligned): turning moves points into other cells
struct Grid : GridShape {
    // band points per cell, indexed by at(); saturates at the type's maximum
    std::vector<std::uint16_t> num_points_in_cell;
    // same index, mean x y of those points; centers sit on a lattice, and at 45 degrees whole
    // diagonals of centers land in one dominant_yaw bin (room_around scored 45 instead of 85.5)
    std::vector<Eigen::Vector2d> mean;
};

/// Counts the points between band_lo and band_hi, metres above the floor, per cell of a grid
/// that covers those points only: floor, ceiling and stray points outside the band neither
/// fill it nor grow it. Points with intensity below min_intensity are left out the same way, so a
/// weak return past glass never counts as wall. Throws when the band would be too large for one
/// level.
Grid build_grid(const std::vector<LidarPoint>& aligned, const Plane& floor, double band_lo,
                double band_hi, double cell, double min_intensity = 0.0);

/// Returns the mean point of every cell holding at least min_column points.
// min_column keeps one-voxel specks from voting in dominant_yaw
std::vector<Eigen::Vector2d> band_cells(const Grid& grid, std::uint16_t min_column);

}  // namespace vcortex
