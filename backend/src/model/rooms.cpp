#include "vcortex/model/rooms.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <queue>
#include <string>
#include <tuple>
#include <utility>

#include <Eigen/Geometry>

#include "vcortex/model/geometry/grids.hpp"
#include "vcortex/model/geometry/vectors.hpp"

namespace vcortex {

namespace {

/// Room label per grid cell: walls and closed doors are drawn in, then each room is flooded.
struct Mask {
    const Grid& grid;
    std::vector<int> label;  // -1 blocked, 0 free and unseen, k room k

    explicit Mask(const Grid& g)
        : grid(g),
          label(static_cast<std::size_t>(g.width) * static_cast<std::size_t>(g.height), 0) {}

    int& at(int ix, int iy) { return label[vcortex::at(grid, ix, iy)]; }

    // every cell the box touches, not only cells whose center it covers: a 7 cm wall can
    // fall between two centers and leave a leak
    void block(double x0, double x1, double y0, double y1) {
        const auto first = [&](double v, double o) {
            return static_cast<int>(std::floor((v - o) / grid.cell + kRoundingMargin));
        };
        const auto last = [&](double v, double o) {
            return static_cast<int>(std::ceil((v - o) / grid.cell - kRoundingMargin)) - 1;
        };
        const int ix0 = std::max(0, first(x0, grid.origin.x()));
        const int ix1 = std::min(grid.width - 1, last(x1, grid.origin.x()));
        const int iy0 = std::max(0, first(y0, grid.origin.y()));
        const int iy1 = std::min(grid.height - 1, last(y1, grid.origin.y()));
        for (int iy = iy0; iy <= iy1; ++iy) {
            for (int ix = ix0; ix <= ix1; ++ix) at(ix, iy) = -1;
        }
    }

    void block(const WallBox& w) {
        const double half = w.thickness / 2.0;
        if (w.axis == Axis::X) {
            block(w.center - half, w.center + half, w.from, w.to);
        } else {
            block(w.from, w.to, w.center - half, w.center + half);
        }
    }
};

// two pieces of one wall line with a short gap between them: a door, closed so the fill stops
void close_doors(const std::vector<WallBox>& walls, double door_max, Mask& m) {
    for (const WallBox& a : walls) {
        for (const WallBox& b : walls) {
            const double gap = b.from - a.to;
            if (&a == &b || a.axis != b.axis || gap <= 0.0 || gap > door_max + kRoundingMargin ||
                std::abs(a.center - b.center) > (a.thickness + b.thickness) / 2.0) {
                continue;
            }
            WallBox door;
            door.axis = a.axis;
            door.center = (a.center + b.center) / 2.0;
            door.thickness = std::min(a.thickness, b.thickness);
            door.from = a.to;
            door.to = b.from;
            m.block(door);
        }
    }
}

/// What one flood reached.
struct Fill {
    std::size_t cells = 0;
    Eigen::AlignedBox2i cell_box;  // first and last cell reached in x and y
    bool leaked = false;           // reached the grid edge: a wall is missing, so the room is open
};

// 4 neighbours, not 8: diagonal steps slip between two wall cells that meet at a corner
Fill flood(Mask& m, int sx, int sy, int k) {
    const Grid& g = m.grid;
    Fill f;
    // labelled when queued, not when taken out, so no cell is queued twice
    const auto add_cell = [&](std::size_t index) {
        m.label[index] = k;
        ++f.cells;
        const Eigen::Vector2i cell = coordinates_of(g, index);
        f.cell_box.extend(cell);
        if (cell.x() == 0 || cell.y() == 0 || cell.x() == g.width - 1 || cell.y() == g.height - 1) {
            f.leaked = true;
        }
    };
    const std::size_t start = at(g, sx, sy);
    add_cell(start);
    std::queue<std::size_t> to_visit;
    to_visit.push(start);
    bfs(g, std::move(to_visit), [&](std::size_t, std::size_t to) {
        if (m.label[to] != 0) return false;
        add_cell(to);
        return true;
    });
    return f;
}

// the face on the room side lies within wall_touch_distance of the outline, and the wall
// runs along that side
bool touches(const WallBox& w, double x0, double x1, double y0, double y1, double d) {
    const double half = w.thickness / 2.0;
    if (w.axis == Axis::X) {
        if (std::min(w.to, y1) - std::max(w.from, y0) <= 0.0) return false;
        return std::abs(w.center + half - x0) <= d + kRoundingMargin ||
               std::abs(w.center - half - x1) <= d + kRoundingMargin;
    }
    if (std::min(w.to, x1) - std::max(w.from, x0) <= 0.0) return false;
    return std::abs(w.center + half - y0) <= d + kRoundingMargin ||
           std::abs(w.center - half - y1) <= d + kRoundingMargin;
}

}  // namespace

std::vector<Room> find_rooms(const std::vector<WallBox>& walls, const Grid& grid,
                             const Trajectory& aligned_traj, double door_max, const RoomParams& p) {
    Mask m(grid);
    for (const WallBox& w : walls) m.block(w);
    close_doors(walls, door_max, m);

    std::vector<Room> out;
    int k = 0;
    for (const Pose& pose : aligned_traj) {
        const Eigen::Vector2i pose_cell =
            cell_from_position(grid, pose.position.x(), pose.position.y());
        // a pose close to a wall can fall on its drawn cells; later poses cover the room
        if (!is_in_grid(grid, pose_cell.x(), pose_cell.y()) ||
            m.at(pose_cell.x(), pose_cell.y()) != 0) {
            continue;
        }
        const Fill f = flood(m, pose_cell.x(), pose_cell.y(), ++k);
        if (static_cast<double>(f.cells) * grid.cell * grid.cell < p.min_area) continue;

        // TODO: rectilinear outline that follows the cells; the box overstates l-shaped rooms
        const double x0 = grid.origin.x() + f.cell_box.min().x() * grid.cell;
        const double x1 = grid.origin.x() + (f.cell_box.max().x() + 1) * grid.cell;
        const double y0 = grid.origin.y() + f.cell_box.min().y() * grid.cell;
        const double y1 = grid.origin.y() + (f.cell_box.max().y() + 1) * grid.cell;
        Room r;
        r.outline = {{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}};
        r.closed = !f.leaked;
        for (std::size_t i = 0; i < walls.size(); ++i) {
            if (touches(walls[i], x0, x1, y0, y1, p.wall_touch_distance)) {
                r.wall_ids.push_back(walls[i].id);
            }
        }
        out.push_back(r);
    }
    // ids by lower-left corner, not by pose order: the same map gives the same ids however
    // the robot walked it
    std::sort(out.begin(), out.end(), [](const Room& a, const Room& b) {
        return std::tie(a.outline[0].x(), a.outline[0].y()) <
               std::tie(b.outline[0].x(), b.outline[0].y());
    });
    for (std::size_t i = 0; i < out.size(); ++i) out[i].id = "room-" + std::to_string(i + 1);
    return out;
}

}  // namespace vcortex
