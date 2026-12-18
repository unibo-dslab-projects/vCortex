#pragma once

#include <filesystem>

#include "vcortex/entities/snapshot.hpp"

namespace vcortex {

/// Loads the map from the given PCD file, and the trajectory from trajectory.tum beside it,
/// throwing on any error. The trajectory is required: rooms are found along the path.
Survey load_offline(const std::filesystem::path& pcd_file);

}  // namespace vcortex
