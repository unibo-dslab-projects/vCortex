#pragma once

#include <vector>

#include <Eigen/Geometry>

#include "vcortex/entities/lidar_point.hpp"

namespace vcortex {

/// Throws when points is empty.
Eigen::AlignedBox3f get_points_bounding_box(const std::vector<LidarPoint>& points);

}  // namespace vcortex
