#include <doctest/doctest.h>

#include <algorithm>
#include <memory>
#include <random>
#include <vector>

#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "vcortex/model/clean.hpp"

namespace vcortex {
namespace {

constexpr int kMeanNeighbours = 20;
constexpr double kStddevMultiplier = 2.0;
// the limit falls among the usual distances, so one wrong distance changes the points kept
constexpr double kLimitAtTheMean = 0.0;
constexpr float kIntensity = 120.0F;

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

std::vector<Eigen::Vector3f> positions_of(const std::vector<LidarPoint>& points) {
    std::vector<Eigen::Vector3f> positions;
    for (const LidarPoint& point : points) positions.push_back(point.position);
    return positions;
}

std::vector<Eigen::Vector3f> positions_kept_by_pcl(const std::vector<LidarPoint>& points,
                                                   int mean_k, double stddev_mul) {
    const auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    for (const LidarPoint& point : points) {
        cloud->push_back({point.position.x(), point.position.y(), point.position.z()});
    }
    pcl::StatisticalOutlierRemoval<pcl::PointXYZ> filter;
    filter.setInputCloud(cloud);
    filter.setMeanK(mean_k);
    filter.setStddevMulThresh(stddev_mul);
    pcl::Indices kept_indices;
    filter.filter(kept_indices);
    std::vector<Eigen::Vector3f> positions;
    for (const pcl::index_t index : kept_indices) {
        positions.push_back(points[static_cast<std::size_t>(index)].position);
    }
    return positions;
}

float random_between(float low, float high, std::mt19937& random) {
    return std::uniform_real_distribution<float>(low, high)(random);
}

// a square floor slab from x = left, with one point in floating_one_in up to 8 m above it
LidarPoint random_point(float left, float side, unsigned int floating_one_in,
                        std::mt19937& random) {
    const bool is_floating = random() % floating_one_in == 0;
    LidarPoint point;
    point.position = {random_between(left, left + side, random), random_between(0.0F, side, random),
                      random_between(0.0F, is_floating ? 8.0F : 0.1F, random)};
    return point;
}

}  // namespace

TEST_CASE("a point far from all others is dropped, and the rest keep their order and intensity") {
    const std::vector<LidarPoint> points = block_and_far_point();

    const std::vector<LidarPoint> kept =
        OutlierFilter().drop_outliers(points, kMeanNeighbours, kStddevMultiplier);

    CHECK_FALSE(holds_far_point(kept));
    REQUIRE(kept.size() == points.size() - 1);
    CHECK(kept.front().position == points.front().position);
    CHECK(kept.back().position == points[points.size() - 2].position);
    CHECK(kept.front().intensity == kIntensity);
}

TEST_CASE("no more points than neighbours asked for are kept as they are") {
    std::vector<LidarPoint> points = block_and_far_point();
    points.erase(points.begin(), points.end() - kMeanNeighbours);

    CHECK(OutlierFilter().drop_outliers(points, kMeanNeighbours, kStddevMultiplier).size() ==
          points.size());
}

TEST_CASE("a map that grows, moves and shrinks keeps the points pcl keeps on the whole map") {
    constexpr std::size_t kAddedPoints = 150;
    for (unsigned int seed = 0; seed < 20; ++seed) {
        std::mt19937 random(seed);
        const float side = random_between(1.0F, 4.0F, random);
        // many floating points make neighbours that lie metres apart
        const unsigned int floating_one_in = seed % 2 == 0 ? 20 : 3;
        OutlierFilter filter;
        std::vector<LidarPoint> points;
        for (int step = 0; step < 8; ++step) {
            CAPTURE(seed);
            CAPTURE(step);
            // the map grows at one end, so the other end must keep what it remembers
            const float left = static_cast<float>(step) * side;
            for (std::size_t i = 0; i < kAddedPoints; ++i) {
                points.push_back(random_point(left, side, floating_one_in, random));
            }
            // most moves are as small as those of a cube seen again, one goes far
            for (int i = 0; i < 15; ++i) {
                const float reach = i == 0 ? 3.0F : 0.02F;
                points[points.size() - 1 - random() % kAddedPoints].position +=
                    Eigen::Vector3f(random_between(-reach, reach, random),
                                    random_between(-reach, reach, random), 0.0F);
            }
            if (step == 5) points.resize(points.size() / 2);

            const std::vector<LidarPoint> kept =
                filter.drop_outliers(points, kMeanNeighbours, kLimitAtTheMean);

            CHECK(positions_of(kept) ==
                  positions_kept_by_pcl(points, kMeanNeighbours, kLimitAtTheMean));
        }
    }
}

TEST_CASE("a point that stays alone when its neighbours leave is dropped") {
    std::vector<LidarPoint> points = block_and_far_point();
    const Eigen::Vector3f far_position = points.back().position;
    for (int i = 1; i <= kMeanNeighbours; ++i) {
        LidarPoint neighbour;
        neighbour.position =
            far_position + Eigen::Vector3f(0.0F, 0.0F, 0.005F) * static_cast<float>(i);
        points.push_back(neighbour);
    }
    OutlierFilter filter;
    REQUIRE(holds_far_point(filter.drop_outliers(points, kMeanNeighbours, kStddevMultiplier)));

    for (LidarPoint& point : points) {
        if (point.position.z() > 0.0F && point.position.x() > 5.0F) point.position.x() = 0.0F;
    }

    CHECK_FALSE(holds_far_point(filter.drop_outliers(points, kMeanNeighbours, kStddevMultiplier)));
}

TEST_CASE("a lone point far from its neighbours is measured to the nearest ones on a second call") {
    std::vector<LidarPoint> points;
    const auto add_cluster = [&points](float x) {
        for (int i = 0; i <= kMeanNeighbours; ++i) {
            LidarPoint point;
            point.position = {x, 0.0F, 0.001F * static_cast<float>(i)};
            points.push_back(point);
        }
    };
    const Eigen::Vector3f lone_position(2.0F, 0.0F, 0.0F);
    add_cluster(lone_position.x() - 0.70F);
    // the farther cluster shares a 0.5 m cube with the lone point or its next one, the nearer
    // one does not
    add_cluster(lone_position.x() + 0.95F);
    LidarPoint lone_point;
    lone_point.position = lone_position;
    points.push_back(lone_point);
    LidarPoint stray;
    stray.position = {-20.0F, 0.0F, 0.0F};
    points.push_back(stray);
    // puts the limit at 0.76 m, between the two clusters
    constexpr double kLimitBetweenClusters = 0.08;
    OutlierFilter filter;
    filter.drop_outliers(points, kMeanNeighbours, kLimitBetweenClusters);

    const std::vector<LidarPoint> kept =
        filter.drop_outliers(points, kMeanNeighbours, kLimitBetweenClusters);

    REQUIRE(kept.size() == points.size() - 1);
    CHECK(kept.back().position == lone_position);
}

TEST_CASE("another number of neighbours forgets the distances of the last call") {
    std::mt19937 random(1);
    std::vector<LidarPoint> points;
    for (int i = 0; i < 500; ++i) points.push_back(random_point(0.0F, 2.0F, 20, random));
    OutlierFilter filter;
    filter.drop_outliers(points, kMeanNeighbours, kStddevMultiplier);

    const std::vector<LidarPoint> kept = filter.drop_outliers(points, 3, kStddevMultiplier);

    CHECK(positions_of(kept) == positions_kept_by_pcl(points, 3, kStddevMultiplier));
}

}  // namespace vcortex
