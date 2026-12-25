#pragma once

#include <cstddef>
#include <vector>

#include "vcortex/model/floor/free_space.hpp"
#include "vcortex/model/geometry/vectors.hpp"
#include "vcortex/model/grid.hpp"
#include "vcortex/model/settings.hpp"

namespace vcortex {

/// outward is +1 towards larger coordinates of the axis, -1 towards smaller ones.
struct Direction {
    Axis axis = Axis::X;
    int outward = 1;
};

/// Aligned frame, metres.
struct OutlineSide {
    Direction direction;          // the axis the wall is across, and which way is out
    double face = 0.0;            // where the wall's inner face sits on that axis
    double from = 0.0, to = 0.0;  // where the wall starts and ends along it
};

/// One outline per room of space, at index room - 1. grid starts at outline.band_lo and has the
/// same cells as space. A wall between two rooms is in both outlines.
std::vector<std::vector<OutlineSide>> find_room_outlines(const FreeSpace& space, const Grid& grid,
                                                         const OutlineParams& parameters);

}  // namespace vcortex
