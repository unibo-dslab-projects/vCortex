#pragma once

#include <filesystem>

#include "vcortex/entities/snapshot.hpp"

namespace vcortex {

/// Struct representing the offline input, including the map and trajectory
struct OfflineInput {
    Snapshot snapshot;
    Trajectory trajectory;
};

/// Loads the map from the given PCD file, and the trajectory from trajectory.tum beside it,
/// throwing on any error. The trajectory is required: rooms are found along the path.
OfflineInput load_offline(const std::filesystem::path& pcd_file);

}  // namespace vcortex
