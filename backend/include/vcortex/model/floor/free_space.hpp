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

/// Floor reached from the poses cell by cell, over seen floor that holds no low point, so the
/// floor under a desk counts. It is cut into rooms where a disk a little wider than door_max no
/// longer fits between tall cells: a door between walls splits two rooms, an aisle between desks
/// does not. So a space narrower than door_max is a passage of the room next to it, not a room.
/// A room opens only from a pose; a room seen through a door belongs to the walked room next
/// to it until the robot walks in. Reached floor where the disk fits nowhere, such as a lone
/// narrow corridor, is a room of its own, so every reached cell has a room.
struct FreeSpace {
    std::vector<std::uint32_t> room_of_cell;  // same index as Grid::num_points_in_cell; 0 = no room
    std::size_t room_count = 0;               // rooms are numbered 1..room_count
    double area = 0.0;                        // square metres, all rooms together
};

/// Aligned frame; same cells as grid, so later steps read both with one index. Recomputed from
/// scratch on each call, so room numbers can change between two calls on a growing map.
/// door_max is WallParams::door_max, the widest door, in metres: the final rooms close the same
/// gaps, so both steps agree on what a door is.
FreeSpace find_floor_rooms(const std::vector<LidarPoint>& aligned, const Plane& floor,
                           const Grid& grid, const Trajectory& trajectory,
                           const FreeSpaceParams& params, double door_max);

}  // namespace vcortex
