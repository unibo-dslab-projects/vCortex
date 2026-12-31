#pragma once

#include <vector>

#include "vcortex/entities/building.hpp"
#include "vcortex/entities/lidar_point.hpp"
#include "vcortex/model/floor/floor.hpp"
#include "vcortex/model/settings.hpp"

namespace vcortex {

std::vector<Object> find_objects(const std::vector<LidarPoint>& furniture_points,
                                 const Plane& floor, const ObjectParams& parameters);

}  // namespace vcortex
