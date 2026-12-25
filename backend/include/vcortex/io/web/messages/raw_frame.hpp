#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "vcortex/entities/lidar_point.hpp"

namespace vcortex {

// points keep the backend's order, so the n-th record has index n and three.js takes the bytes
// without a copy
inline constexpr std::size_t kRawMapRecordSize = 12;

// ends with the index of the point to replace: a voxel the source updates must not be appended
// twice
inline constexpr std::size_t kRawDeltaRecordSize = 16;

std::string encode_raw_map(std::uint32_t run_id, std::uint32_t seq,
                           const std::vector<LidarPoint>& points);

/// indices holds one per point, as MapStore::put_delta returns them.
std::string encode_raw_delta(std::uint32_t run_id, std::uint32_t seq,
                             const std::vector<LidarPoint>& points,
                             const std::vector<std::uint32_t>& indices);

}  // namespace vcortex
