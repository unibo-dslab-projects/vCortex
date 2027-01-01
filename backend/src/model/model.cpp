#include "vcortex/model/model.hpp"

#include <chrono>
#include <cmath>
#include <utility>
#include <vector>

#include <Eigen/Geometry>

#include "vcortex/model/align.hpp"
#include "vcortex/model/floor/floor.hpp"
#include "vcortex/model/floor/free_space.hpp"
#include "vcortex/model/geometry/vectors.hpp"
#include "vcortex/model/grid.hpp"
#include "vcortex/model/object/objects.hpp"
#include "vcortex/model/rooms.hpp"
#include "vcortex/model/wall/outline.hpp"
#include "vcortex/model/wall/walls.hpp"

namespace vcortex {

namespace {

constexpr double kRadToDeg = 180.0 / static_cast<double>(EIGEN_PI);

struct SquaredMap {
    std::vector<LidarPoint> points;
    Trajectory trajectory;
    Plane floor;
};

// turns about z only, so heights need no fix
SquaredMap turn_square(std::vector<LidarPoint> points, Trajectory trajectory, Plane floor,
                       double yaw) {
    const Eigen::Rotation2Dd to_aligned(-yaw);
    for (LidarPoint& p : points) {
        p.position.head<2>() = (to_aligned * p.position.head<2>().cast<double>()).cast<float>();
    }
    for (Pose& p : trajectory) {
        p.position.head<2>() = to_aligned * p.position.head<2>();
        p.yaw -= yaw;
    }
    // z = a x + b y + c holds in both frames once (a, b) turns with the points
    const Eigen::Vector2d aligned_slope = to_aligned * Eigen::Vector2d(floor.a, floor.b);
    floor.a = aligned_slope.x();
    floor.b = aligned_slope.y();
    return {std::move(points), std::move(trajectory), floor};
}

void put_objects_in_rooms(std::vector<Object>& objects, const std::vector<Room>& rooms) {
    for (Object& o : objects) {
        for (const Room& r : rooms) {
            if (r.closed() && inside(o.center, r.outline)) {
                o.room_id = r.id;
                break;
            }
        }
    }
}

Level turn_back(const std::vector<WallBox>& walls, std::vector<Room> rooms,
                std::vector<Object> objects, double yaw) {
    const Eigen::Rotation2Dd to_map(yaw);
    Level level;
    level.walls.reserve(walls.size());
    for (const WallBox& box : walls) {
        const bool is_constant_x = box.axis == Axis::X;
        const Eigen::Vector2d start = is_constant_x ? Eigen::Vector2d{box.center, box.from}
                                                    : Eigen::Vector2d{box.from, box.center};
        const Eigen::Vector2d end = is_constant_x ? Eigen::Vector2d{box.center, box.to}
                                                  : Eigen::Vector2d{box.to, box.center};
        level.walls.push_back(
            {box.id, to_map * start, to_map * end, box.thickness, box.num_points});
    }
    for (Room& r : rooms) {
        for (Eigen::Vector2d& v : r.outline) v = to_map * v;
        for (auto& [start, end] : r.gaps) {
            start = to_map * start;
            end = to_map * end;
        }
    }
    for (Object& o : objects) {
        o.center = to_map * o.center;
        o.yaw += yaw;
    }
    level.rooms = std::move(rooms);
    level.objects = std::move(objects);
    return level;
}

// plane height under the middle of the walls, not c: c is the height at the map origin,
// which may lie metres outside a tilted building
double floor_height_under(const std::vector<Eigen::Vector2d>& wall_cells, const Plane& floor) {
    Eigen::Vector2d mid = Eigen::Vector2d::Zero();
    for (const Eigen::Vector2d& v : wall_cells) mid += v;
    if (!wall_cells.empty()) mid /= static_cast<double>(wall_cells.size());
    return floor.a * mid.x() + floor.b * mid.y() + floor.c;
}

}  // namespace

ModelResult run_model(const Snapshot& snap, const Trajectory& traj, const ModelSettings& settings,
                      OutlierFilter& outlier_filter) {
    const auto t0 = std::chrono::steady_clock::now();
    const CandidateParams& cp = settings.candidates;
    // walls are read in a band above the floor and below the ceiling, where neither shows up
    const double band_hi = settings.wall_height - cp.band_top_margin;

    ModelResult res;
    res.cleaned = outlier_filter.drop_outliers(snap.points, settings.outlier_mean_k,
                                               settings.outlier_stddev_mul);
    // heights are taken above the plane, so the cloud is never levelled
    const Plane floor = find_floor(res.cleaned);
    const std::vector<Eigen::Vector2d> wall_cells =
        band_cells(build_grid(res.cleaned, floor, cp.band_lo, band_hi, cp.cell), cp.min_column);
    const double yaw = dominant_yaw(wall_cells);
    const SquaredMap squared = turn_square(res.cleaned, traj, floor, yaw);

    // from outline.band_lo, not band_lo: wall and glass bases under it bound the rooms too
    const Grid grid = build_grid(squared.points, squared.floor, settings.outline.band_lo, band_hi,
                                 cp.cell, settings.outline.min_intensity);
    const FreeSpace space =
        find_floor_zones(squared.points, squared.floor, grid, squared.trajectory,
                         settings.free_space, settings.walls.door_max);
    const std::vector<std::vector<OutlineSide>> room_outlines =
        find_room_outlines(space, grid, settings.outline);
    const WallsAndFurniture found = find_walls(room_outlines, squared.points, squared.floor,
                                               cp.band_lo, band_hi, settings.walls);
    std::vector<Object> objects =
        find_objects(found.furniture_points, squared.floor, settings.objects);
    std::vector<Room> rooms =
        find_rooms(found.walls, grid, space, squared.trajectory, settings.walls, settings.rooms);
    // room per object while both are still in the aligned frame
    put_objects_in_rooms(objects, rooms);

    Level level = turn_back(found.walls, std::move(rooms), std::move(objects), yaw);
    level.id = "level-1";
    level.floor_z = floor_height_under(wall_cells, floor);
    level.wall_height = settings.wall_height;
    level.wall_height_source = settings.wall_height_source;

    ModelReport& rep = res.report;
    rep.points_in = snap.points.size();
    rep.after_outliers = res.cleaned.size();
    rep.floor_tilt_deg = std::atan(std::hypot(floor.a, floor.b)) * kRadToDeg;
    rep.yaw_deg = yaw * kRadToDeg;
    rep.poses = traj.size();
    rep.walls = level.walls.size();
    rep.rooms = level.rooms.size();
    rep.objects = level.objects.size();
    rep.free_space_area = space.area;
    rep.free_space_rooms = space.zone_count;
    for (const std::vector<OutlineSide>& outline : room_outlines) {
        rep.outline_sides += outline.size();
    }

    res.building = {snap.run_id, snap.seq, {}};
    res.building.levels.push_back(std::move(level));
    rep.duration_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    return res;
}

}  // namespace vcortex
