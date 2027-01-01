#include "vcortex/model/clean.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/kdtree.h>
#include <pcl/types.h>

namespace vcortex {

namespace {

// most points have all their neighbours well within it; a power of two, so that dividing a
// position by it, or by its doubles, rounds nothing
constexpr float kNearMetres = 0.5F;
// distances are rounded: one just under the side of a cell may be just over it
constexpr float kTrustedShareOfSide = 0.99F;

// the cubes of space near some marked positions. The table has a fixed size, so two cubes can
// share a place: a far position may then count as near, but a near one never counts as far
class NearbyCubes {
public:
    explicit NearbyCubes(float side_metres) : side_(side_metres), is_marked_(kPlaceCount, 0) {}

    // marks at least every position within one side of this one
    void mark_around(const Eigen::Vector3f& position) {
        const Cube cube = cube_of(position);
        for (std::int64_t dx = -1; dx <= 1; ++dx) {
            for (std::int64_t dy = -1; dy <= 1; ++dy) {
                for (std::int64_t dz = -1; dz <= 1; ++dz) {
                    is_marked_[place_of(cube + Cube(dx, dy, dz))] = 1;
                }
            }
        }
    }
    bool holds(const Eigen::Vector3f& position) const {
        return is_marked_[place_of(cube_of(position))] != 0;
    }

private:
    using Cube = Eigen::Matrix<std::int64_t, 3, 1>;
    static constexpr std::size_t kPlaceCount = std::size_t{1} << 20;

    Cube cube_of(const Eigen::Vector3f& position) const {
        return (position / side_).array().floor().cast<std::int64_t>();
    }
    static std::size_t place_of(const Cube& cube) {
        // large odd primes spread neighbouring cubes across the table
        const std::uint64_t hash = static_cast<std::uint64_t>(cube.x()) * 73856093ULL ^
                                   static_cast<std::uint64_t>(cube.y()) * 19349663ULL ^
                                   static_cast<std::uint64_t>(cube.z()) * 83492791ULL;
        return static_cast<std::size_t>(hash) % kPlaceCount;
    }

    float side_;
    std::vector<std::uint8_t> is_marked_;
};

pcl::PointXYZ to_pcl(const LidarPoint& point) {
    return {point.position.x(), point.position.y(), point.position.z()};
}

// finds the points whose neighbours may differ from last time: those near a position that a point
// left or took, and those whose neighbours lie too far apart to tell
std::vector<std::size_t> points_to_search(const std::vector<LidarPoint>& points,
                                          const std::vector<Neighbourhood>& last) {
    NearbyCubes changed(kNearMetres);
    for (std::size_t i = 0; i < std::max(points.size(), last.size()); ++i) {
        const bool is_in_both = i < points.size() && i < last.size();
        if (is_in_both && points[i].position == last[i].position) continue;
        if (i < points.size()) changed.mark_around(points[i].position);
        if (i < last.size()) changed.mark_around(last[i].position);
    }

    std::vector<std::size_t> indices;
    for (std::size_t i = 0; i < points.size(); ++i) {
        // a point past the end of last is new, so changed holds it
        if (changed.holds(points[i].position) ||
            last[i].furthest_distance > kNearMetres * kTrustedShareOfSide) {
            indices.push_back(i);
        }
    }
    return indices;
}

// searches only among the points within radius of the wanted ones, and returns the wanted points
// that may have a neighbour outside it
std::vector<std::size_t> search_within(float radius, const std::vector<LidarPoint>& points,
                                       const std::vector<std::size_t>& wanted, int mean_k,
                                       std::vector<Neighbourhood>& neighbourhoods) {
    NearbyCubes region(radius);
    for (const std::size_t index : wanted) region.mark_around(points[index].position);
    const auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    for (const LidarPoint& point : points) {
        if (region.holds(point.position)) cloud->push_back(to_pcl(point));
    }
    // the nearest neighbour of a point is the point itself
    const int neighbour_count = mean_k + 1;
    if (cloud->size() < static_cast<std::size_t>(neighbour_count)) return wanted;

    const bool is_whole_map = cloud->size() == points.size();
    pcl::search::KdTree<pcl::PointXYZ> tree;
    tree.setInputCloud(cloud);
    pcl::Indices neighbours;
    std::vector<float> squared_distances;
    std::vector<std::size_t> unsure;
    for (const std::size_t index : wanted) {
        tree.nearestKSearch(to_pcl(points[index]), neighbour_count, neighbours, squared_distances);
        const float furthest_distance = std::sqrt(squared_distances.back());
        if (!is_whole_map && furthest_distance > radius * kTrustedShareOfSide) {
            unsure.push_back(index);
            continue;
        }
        double distance_sum = 0.0;
        for (const float squared_distance : squared_distances) {
            distance_sum += std::sqrt(squared_distance);
        }
        neighbourhoods[index] = {points[index].position, static_cast<float>(distance_sum / mean_k),
                                 furthest_distance};
    }
    return unsure;
}

double largest_usual_distance(const std::vector<Neighbourhood>& neighbourhoods, double stddev_mul) {
    double sum = 0.0;
    double squared_sum = 0.0;
    for (const Neighbourhood& neighbourhood : neighbourhoods) {
        sum += neighbourhood.mean_distance;
        squared_sum += neighbourhood.mean_distance * neighbourhood.mean_distance;
    }
    const auto count = static_cast<double>(neighbourhoods.size());
    const double variance = (squared_sum - sum * sum / count) / (count - 1.0);
    return sum / count + stddev_mul * std::sqrt(variance);
}

}  // namespace

std::vector<LidarPoint> OutlierFilter::drop_outliers(const std::vector<LidarPoint>& points,
                                                     int mean_k, double stddev_mul) {
    // taken out of the member, so a call that throws leaves no half updated memory behind
    std::vector<Neighbourhood> neighbourhoods = std::exchange(last_neighbourhoods_, {});
    // too few points carry no statistics
    if (points.size() <= static_cast<std::size_t>(mean_k)) return points;

    if (std::exchange(last_mean_k_, mean_k) != mean_k) neighbourhoods.clear();
    std::vector<std::size_t> wanted = points_to_search(points, neighbourhoods);
    neighbourhoods.resize(points.size());
    for (float radius = kNearMetres; !wanted.empty(); radius *= 2.0F) {
        wanted = search_within(radius, points, wanted, mean_k, neighbourhoods);
    }

    const double limit = largest_usual_distance(neighbourhoods, stddev_mul);
    std::vector<LidarPoint> kept_points;
    kept_points.reserve(points.size());
    for (std::size_t i = 0; i < points.size(); ++i) {
        // written so that a limit that is not a number, from equal distances, drops nothing
        if (!(neighbourhoods[i].mean_distance > limit)) kept_points.push_back(points[i]);
    }
    last_neighbourhoods_ = std::move(neighbourhoods);
    return kept_points;
}

}  // namespace vcortex
