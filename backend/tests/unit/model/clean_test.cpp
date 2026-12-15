#include <doctest/doctest.h>

#include <algorithm>
#include <vector>

#include "vcortex/model/clean.hpp"

namespace vcortex {
namespace {

constexpr int kMeanNeighbours = 20;
constexpr double kStddevMultiplier = 2.0;
constexpr float kIntensity = 120.0F;

/// A 10 x 10 x 10 block of points 5 cm apart, then one point 10 m away from it.
std::vector<LidarPoint> block_and_far_point() {
    std::vector<LidarPoint> points;
    for (int x = 0; x < 10; ++x) {
        for (int y = 0; y < 10; ++y) {
            for (int z = 0; z < 10; ++z) {
                LidarPoint point;
                point.position = Eigen::Vector3f(static_cast<float>(x), static_cast<float>(y),
                                                 static_cast<float>(z)) *
                                 0.05F;
                point.intensity = kIntensity;
                points.push_back(point);
            }
        }
    }
    LidarPoint far_point;
    far_point.position = {10.0F, 0.0F, 0.0F};
    points.push_back(far_point);
    return points;
}

bool holds_far_point(const std::vector<LidarPoint>& points) {
    return std::any_of(points.begin(), points.end(),
                       [](const LidarPoint& point) { return point.position.x() > 5.0F; });
}

}  // namespace

TEST_CASE("a point far from all others is dropped, and the rest keep their order and intensity") {
    const std::vector<LidarPoint> points = block_and_far_point();

    const std::vector<LidarPoint> kept = drop_outliers(points, kMeanNeighbours, kStddevMultiplier);

    CHECK_FALSE(holds_far_point(kept));
    REQUIRE(kept.size() == points.size() - 1);
    CHECK(kept.front().position == points.front().position);
    CHECK(kept.back().position == points[points.size() - 2].position);
    CHECK(kept.front().intensity == kIntensity);
}

TEST_CASE("no more points than neighbours asked for are kept as they are") {
    std::vector<LidarPoint> points = block_and_far_point();
    points.erase(points.begin(), points.end() - kMeanNeighbours);

    CHECK(drop_outliers(points, kMeanNeighbours, kStddevMultiplier).size() == points.size());
}

}  // namespace vcortex
