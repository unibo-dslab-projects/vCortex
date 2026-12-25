#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "vcortex/entities/lidar_point.hpp"
#include "vcortex/model/geometry/grids.hpp"

namespace vcortex {

struct ObjectGrid : GridShape {
    std::vector<std::uint8_t> is_occupied;
    // the cell of every input point, same order as the input, so pieces map back to points
    std::vector<std::size_t> cell_of_point;
};

/// Throws when the points, padding included, need more than kMaxGridCells cells.
ObjectGrid build_object_grid(const std::vector<LidarPoint>& furniture_points, double cell,
                             int padding_cells, int cell_min_points);

}  // namespace vcortex
