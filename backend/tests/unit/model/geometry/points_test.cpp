#include <doctest/doctest.h>

#include <stdexcept>
#include <vector>

#include "vcortex/model/geometry/points.hpp"

namespace vcortex {

TEST_CASE("the bounding box spans every point") {
    const std::vector<LidarPoint> points = {{{1.0F, -2.0F, 0.5F}}, {{-1.0F, 3.0F, 2.0F}}};

    const Eigen::AlignedBox3f box = get_points_bounding_box(points);

    CHECK(box.min() == Eigen::Vector3f(-1.0F, -2.0F, 0.5F));
    CHECK(box.max() == Eigen::Vector3f(1.0F, 3.0F, 2.0F));
}

TEST_CASE("no points give no bounding box") {
    CHECK_THROWS_AS(get_points_bounding_box({}), std::invalid_argument);
}

}  // namespace vcortex
