#pragma once

#include <vector>

#include <Eigen/Core>

#include "vcortex/entities/lidar_point.hpp"

namespace vcortex {

/// A point and how far its nearest neighbours are, in metres.
struct Neighbourhood {
    Eigen::Vector3f position = Eigen::Vector3f::Zero();
    float mean_distance = 0.0F;
    float furthest_distance = 0.0F;
};

/// Drops stray points, those farther from their neighbours than usual.
class OutlierFilter {
public:
    /// Same points as pcl::StatisticalOutlierRemoval on the whole map, in the input order. Searches
    /// again only near what changed since the last call: a point is the same one when its index and
    /// its position are.
    // pcl's tutorial values (50, 1.0) cut too much on sparse 5 cm voxel maps
    std::vector<LidarPoint> drop_outliers(const std::vector<LidarPoint>& points, int mean_k,
                                          double stddev_mul);

private:
    std::vector<Neighbourhood> last_neighbourhoods_;
    int last_mean_k_ = 0;
};

}  // namespace vcortex
