#include <doctest/doctest.h>

#include "vcortex/entities/snapshot.hpp"

namespace vcortex {
namespace {

Pose pose_at(double x, double y, double z = 0.0) {
    Pose pose;
    pose.position = {x, y, z};
    return pose;
}

}  // namespace

TEST_CASE("the first pose is always kept") {
    Trajectory trajectory;

    CHECK(append_pose(trajectory, pose_at(5.0, 5.0)));
    CHECK(trajectory.size() == 1);
}

TEST_CASE("a pose closer than kPoseSpacingMetres to the last one is dropped") {
    Trajectory trajectory = {pose_at(0.0, 0.0)};

    CHECK_FALSE(append_pose(trajectory, pose_at(0.1, 0.1)));
    // height does not count: the robot moves on the floor
    CHECK_FALSE(append_pose(trajectory, pose_at(0.0, 0.0, 1.0)));
    CHECK(trajectory.size() == 1);
}

TEST_CASE("a pose kPoseSpacingMetres or more from the last one is kept") {
    Trajectory trajectory = {pose_at(0.0, 0.0)};

    CHECK(append_pose(trajectory, pose_at(kPoseSpacingMetres, 0.0)));
    CHECK(append_pose(trajectory, pose_at(kPoseSpacingMetres, 1.0)));
    CHECK(trajectory.size() == 3);
}

}  // namespace vcortex
