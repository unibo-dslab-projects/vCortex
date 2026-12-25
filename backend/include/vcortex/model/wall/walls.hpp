#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include "vcortex/entities/lidar_point.hpp"
#include "vcortex/model/floor/floor.hpp"
#include "vcortex/model/geometry/vectors.hpp"
#include "vcortex/model/settings.hpp"
#include "vcortex/model/wall/outline.hpp"

namespace vcortex {

/// A wall as the box it fills on the floor: parallel to x or y, so only valid in the aligned
/// frame; metres.
struct WallBox {
    std::string id;
    Axis axis = Axis::X;                   // the wall's normal: X for a wall of constant x
    double center = 0.0, thickness = 0.0;  // centerline, and full width around it
    double from = 0.0, to = 0.0;           // extent along the wall, from <= to
    std::size_t num_points = 0;
};

struct WallsAndFurniture {
    std::vector<WallBox> walls;                // ids "wall-1", "wall-2", ... in sorted order
    std::vector<LidarPoint> furniture_points;  // inside a room outline, far from every wall
};

/// Aligned frame in and out, metres; the band is above the floor. Band points past every outline
/// are in neither output. The rules are stage B of docs/walls.qd.
WallsAndFurniture find_walls(const std::vector<std::vector<OutlineSide>>& room_outlines,
                             const std::vector<LidarPoint>& aligned, const Plane& floor,
                             double band_lo, double band_hi, const WallParams& p);

}  // namespace vcortex
