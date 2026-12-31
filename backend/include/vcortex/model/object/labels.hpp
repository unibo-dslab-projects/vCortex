#pragma once

#include <cstdint>
#include <vector>

#include "vcortex/model/object/grid.hpp"

namespace vcortex {

/// Labels count from 1; 0 means not marked. Cells touching only at a corner are apart.
std::vector<std::uint32_t> label_objects(const ObjectGrid& grid,
                                         const std::vector<std::uint8_t>& marked_cells);

/// Spreads each label to the nearest cells of its own region; region_of_cell is 0 outside every
/// region. Cells of a region that no label reaches get new labels.
std::vector<std::uint32_t> assign_non_labelled_objects(
    const ObjectGrid& grid, const std::vector<std::uint32_t>& labels,
    const std::vector<std::uint32_t>& region_of_cell);

}  // namespace vcortex
