#include <doctest/doctest.h>

#include <vector>

#include <Eigen/Core>

#include "vcortex/model/geometry/vectors.hpp"

namespace vcortex {
namespace {

// an L: a 2 x 2 m square with its top-right 1 x 1 m quarter cut away
const std::vector<Eigen::Vector2d> kLShape = {{0, 0}, {2, 0}, {2, 1}, {1, 1}, {1, 2}, {0, 2}};

}  // namespace

TEST_CASE("a wall of constant x reads x across it and y along it, and the other way round") {
    CHECK(normal_of(Axis::X, 3.0, 7.0) == 3.0);
    CHECK(along_of(Axis::X, 3.0, 7.0) == 7.0);
    CHECK(normal_of(Axis::Y, 3.0, 7.0) == 7.0);
    CHECK(along_of(Axis::Y, 3.0, 7.0) == 3.0);
}

TEST_CASE("two intervals overlap only when they share more than an end") {
    CHECK(overlaps(0.0, 2.0, 1.0, 3.0));
    CHECK(overlaps(0.0, 3.0, 1.0, 2.0));
    CHECK_FALSE(overlaps(0.0, 1.0, 1.0, 2.0));
    CHECK_FALSE(overlaps(0.0, 1.0, 2.0, 3.0));
}

TEST_CASE("a point is inside an L only on its filled part") {
    CHECK(inside({0.5, 0.5}, kLShape));
    CHECK(inside({1.5, 0.5}, kLShape));
    CHECK(inside({0.5, 1.5}, kLShape));
    CHECK_FALSE(inside({1.5, 1.5}, kLShape));  // the cut-away quarter
    CHECK_FALSE(inside({3.0, 0.5}, kLShape));
    CHECK_FALSE(inside({-1.0, 0.5}, kLShape));
}

TEST_CASE("no point is inside an empty polygon") { CHECK_FALSE(inside({0.0, 0.0}, {})); }

}  // namespace vcortex
