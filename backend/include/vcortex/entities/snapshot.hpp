#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Core>

#include "vcortex/entities/lidar_point.hpp"

namespace vcortex {

struct Snapshot {
    std::uint32_t run_id = 0;
    std::uint32_t seq = 0;
    std::vector<LidarPoint> points;
};

struct Pose {
    std::int64_t time_ns = 0;
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double yaw = 0.0;  // radians about z, counter-clockwise from x (ros rep 103)
};

using Trajectory = std::vector<Pose>;

struct Survey {
    Snapshot snapshot;
    Trajectory trajectory;
};

inline constexpr double kPoseSpacingMetres = 0.2;

/// Returns false, and drops the pose, when it is under kPoseSpacingMetres from the last one.
inline bool append_pose(Trajectory& traj, const Pose& p) {
    if (!traj.empty() &&
        std::hypot(p.position.x() - traj.back().position.x(),
                   p.position.y() - traj.back().position.y()) < kPoseSpacingMetres) {
        return false;
    }
    traj.push_back(p);
    return true;
}

}  // namespace vcortex
