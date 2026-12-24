#pragma once

#include <vector>

#include "vcortex/entities/building.hpp"
#include "vcortex/entities/snapshot.hpp"
#include "vcortex/model/floor/free_space.hpp"
#include "vcortex/model/grid.hpp"
#include "vcortex/model/settings.hpp"
#include "vcortex/model/wall/walls.hpp"

namespace vcortex {

/// Splits the floor into rooms bounded by the walls, each one listing the walls around it;
/// aligned frame in and out. Gaps up to wall_params.door_max are doors and split two rooms. A
/// room is closed when walls and doors cover its whole outline; where a wall is missing, the
/// outline ends with the floor seen. Only rooms the robot stood in are returned.
/// space holds the floor reached, with the same cells as grid.
std::vector<Room> find_rooms(const std::vector<WallBox>& walls, const Grid& grid,
                             const FreeSpace& space, const Trajectory& aligned_traj,
                             const WallParams& wall_params, const RoomParams& room_params);

}  // namespace vcortex
