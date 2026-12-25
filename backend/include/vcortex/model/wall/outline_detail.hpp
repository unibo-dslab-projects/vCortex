#pragma once

#include <optional>
#include <vector>

#include "vcortex/model/settings.hpp"
#include "vcortex/model/wall/outline.hpp"

/// Steps of find_room_outlines, open to the tests: each takes plain numbers, so a case is a few
/// lines instead of a drawn room. Not for other callers.
namespace vcortex::detail {

/// What one strip sees, in metres along and across the wall. No face: it found no wall.
struct WallFaceSample {
    double from = 0.0, to = 0.0;
    std::optional<double> face;
};

/// samples are in order along the wall. The rules are step A5 of docs/walls.qd.
std::vector<OutlineSide> find_outline_sides(const std::vector<WallFaceSample>& samples,
                                            Direction direction, const OutlineParams& parameters);

/// Moves the ends of every side to the corners it makes, or leaves them; the order of sides does
/// not matter. The rules are step A6 of docs/walls.qd.
void join_outline_corners(std::vector<OutlineSide>& sides, const OutlineParams& parameters);

}  // namespace vcortex::detail
