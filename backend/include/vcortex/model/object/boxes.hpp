#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Geometry>

#include "vcortex/model/object/grid.hpp"

namespace vcortex {

struct BoxPieces {
    std::vector<std::uint32_t> labels;  // per cell, counting from 1; 0 means no piece
    std::vector<Eigen::AlignedBox2i>
        boxes;  // boxes[label - 1]; cell columns and rows, max included
};

/// Cuts each piece into its largest rectangles, so an L gives 2 boxes. Leftover cells join the
/// nearest box; a piece with no rectangle of min_side_cells gets the bounding box of its cells.
BoxPieces split_into_boxes(const ObjectGrid& grid, const std::vector<std::uint32_t>& labels,
                           int min_side_cells);

}  // namespace vcortex
