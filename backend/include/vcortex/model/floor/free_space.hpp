#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "vcortex/entities/lidar_point.hpp"
#include "vcortex/entities/snapshot.hpp"
#include "vcortex/model/floor/floor.hpp"
#include "vcortex/model/grid.hpp"
#include "vcortex/model/settings.hpp"

namespace vcortex {

/// Floor reached from the poses, cut into zones at doors: a first guess at the rooms, made before
/// any wall is known. Every reached cell has a zone. The rules are step A of docs/rooms.qd.
struct FreeSpace {
    std::vector<std::uint32_t> zone_of_cell;  // same index as Grid::num_points_in_cell; 0 = no zone
    std::vector<std::uint32_t> tall_cells;    // same index; not 0 = a point at door height or above
    std::size_t zone_count = 0;               // zones are numbered 1..zone_count
    double area = 0.0;                        // square metres, all zones together
};

/// Aligned frame, metres. Same cells as grid, so one index reads both. Zone numbers can change
/// between two calls on a growing map.
FreeSpace find_floor_zones(const std::vector<LidarPoint>& aligned, const Plane& floor,
                           const Grid& grid, const Trajectory& trajectory,
                           const FreeSpaceParams& params, double door_max);

}  // namespace vcortex
