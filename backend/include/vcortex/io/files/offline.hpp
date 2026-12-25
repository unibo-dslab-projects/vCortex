#pragma once

#include <filesystem>

#include "vcortex/entities/snapshot.hpp"

namespace vcortex {

/// Needs trajectory.tum beside the file, as rooms are found along the path. Throws on any error.
Survey load_offline(const std::filesystem::path& pcd_file);

}  // namespace vcortex
