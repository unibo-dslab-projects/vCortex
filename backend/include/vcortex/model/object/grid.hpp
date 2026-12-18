#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "vcortex/entities/lidar_point.hpp"
#include "vcortex/model/floor/floor.hpp"
#include "vcortex/model/geometry/grids.hpp"

namespace vcortex {

struct ObjectGrid : GridShape {
    std::vector<std::uint8_t> is_occupied;
    std::vector<std::uint32_t> point_count;
    std::vector<float> top_metres;
    // the cell of every input point, same order as the input, so pieces map back to points
    std::vector<std::size_t> cell_of_point;
};

/// Build the map of furniture points onto a grid, for object detection. Throws when the points
/// would need more than kMaxGridCells cells, padding included.
ObjectGrid build_object_grid(const std::vector<LidarPoint>& furniture_points, const Plane& floor,
                             double cell, int padding_cells, int cell_min_points);

}  // namespace vcortex
