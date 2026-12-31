#pragma once

#include <vector>

#include "vcortex/entities/building.hpp"
#include "vcortex/entities/snapshot.hpp"
#include "vcortex/model/floor/free_space.hpp"
#include "vcortex/model/grid.hpp"
#include "vcortex/model/settings.hpp"
#include "vcortex/model/wall/walls.hpp"

namespace vcortex {

/// Aligned frame in and out; space has the same cells as grid. A room is closed when walls, and
/// doors up to wall_params.door_max, cover its whole outline. Only rooms the robot stood in are
/// returned.
std::vector<Room> find_rooms(const std::vector<WallBox>& walls, const Grid& grid,
                             const FreeSpace& space, const Trajectory& aligned_traj,
                             const WallParams& wall_params, const RoomParams& room_params);

}  // namespace vcortex
