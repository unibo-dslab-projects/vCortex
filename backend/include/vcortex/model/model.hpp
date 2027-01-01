#pragma once

#include <cstddef>
#include <vector>

#include "vcortex/entities/building.hpp"
#include "vcortex/entities/snapshot.hpp"
#include "vcortex/model/clean.hpp"
#include "vcortex/model/settings.hpp"

namespace vcortex {

struct ModelReport {
    std::size_t points_in = 0, after_outliers = 0;
    // floor slope from horizontal; a few degrees means a tilted sensor
    double floor_tilt_deg = 0.0;
    double yaw_deg = 0.0;  // turn that squares the map; walls run along x or y after it
    // poses used; 0: no room is found, so no walls either
    std::size_t poses = 0;
    std::size_t walls = 0, rooms = 0, objects = 0;
    // floor reached from the poses, under desks too; a jump between runs means a hole
    double free_space_area = 0.0;
    std::size_t free_space_rooms = 0;  // rooms the poses walked into
    // all room outlines together; fewer than 4 per room: a direction found no wall face
    std::size_t outline_sides = 0;
    double duration_ms = 0.0;
};

struct ModelResult {
    Building building;
    std::vector<LidarPoint> cleaned;  // for the ply format
    ModelReport report;
};

/// Pure, no i/o: live, offline and tests run the same code. The building is in the source's map
/// frame, not aligned, so it overlays the raw cloud as is. Keep outlier_filter between two runs: it
/// makes the next one faster and never changes the result.
ModelResult run_model(const Snapshot& snap, const Trajectory& traj, const ModelSettings& settings,
                      OutlierFilter& outlier_filter);

}  // namespace vcortex
