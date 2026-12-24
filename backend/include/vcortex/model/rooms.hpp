#pragma once

#include <vector>

#include "vcortex/entities/building.hpp"
#include "vcortex/entities/snapshot.hpp"
#include "vcortex/model/grid.hpp"
#include "vcortex/model/settings.hpp"
#include "vcortex/model/wall/walls.hpp"

namespace vcortex {

/// Splits the floor into rooms bounded by the walls, each one listing the walls around it;
/// aligned frame in and out.
// flood fill from each pose: the robot walks only on free floor, so each pose is in a room
// door_max is WallParams::door_max, gaps up to it are closed so rooms do not flow into each
// other through doors
std::vector<Room> find_rooms(const std::vector<WallBox>& walls, const Grid& grid,
                             const Trajectory& aligned_traj, double door_max, const RoomParams& p);

}  // namespace vcortex
