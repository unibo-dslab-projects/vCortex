#pragma once

#include <cstdint>
#include <vector>

#include "vcortex/entities/lidar_point.hpp"
#include "vcortex/model/floor/floor.hpp"
#include "vcortex/model/geometry/grids.hpp"

namespace vcortex {

// built twice per run (raw for dominant_yaw, then aligned): turning moves points into other cells
struct Grid : GridShape {
    // band points per cell, indexed by at(); saturates at the type's maximum
    std::vector<std::uint16_t> num_points_in_cell;
    // same index, mean x y of those points; centers sit on a lattice, and at 45 degrees whole
    // diagonals of centers land in one dominant_yaw bin (room_around scored 45 instead of 85.5)
    std::vector<Eigen::Vector2d> mean;
};

/// Counts the points from band_lo to band_hi, metres above the floor, with at least min_intensity:
/// weak returns past glass are not wall. Throws when they span too much for one level.
Grid build_grid(const std::vector<LidarPoint>& aligned, const Plane& floor, double band_lo,
                double band_hi, double cell, double min_intensity = 0.0);

/// Mean point of each cell with at least min_column points, so one-voxel specks do not vote in
/// dominant_yaw.
std::vector<Eigen::Vector2d> band_cells(const Grid& grid, std::uint16_t min_column);

}  // namespace vcortex
