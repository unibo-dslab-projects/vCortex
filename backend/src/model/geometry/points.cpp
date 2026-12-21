#include "vcortex/model/geometry/points.hpp"

#include <stdexcept>

namespace vcortex {

Eigen::AlignedBox3f get_points_bounding_box(const std::vector<LidarPoint>& points) {
    if (points.empty()) throw std::invalid_argument("get_points_bounding_box: no points");

    Eigen::AlignedBox3f bounds;
    for (const LidarPoint& point : points) bounds.extend(point.position);
    return bounds;
}

}  // namespace vcortex
