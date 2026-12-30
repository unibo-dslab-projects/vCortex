#include "vcortex/model/rooms.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <queue>
#include <string>
#include <tuple>
#include <utility>

#include <Eigen/Geometry>

#include "vcortex/model/geometry/grids.hpp"
#include "vcortex/model/geometry/vectors.hpp"
#include "vcortex/model/min_cut.hpp"

namespace vcortex {

namespace {

// what a choice costs, against 1 per square metre of seen floor left outside; the result barely
// moves for unseen floor from 0.1 to 0.8 and missing walls from 0.2 to 1.0
constexpr double kUnseenFloorCost = 0.3;  // per square metre inside: furniture hides floor
constexpr double kMissingWallCost = 0.5;  // per metre of outline with no wall on it
// metres of floor furniture along a wall can hide; more than this and the room ended
constexpr double kFurnitureDepth = 1.5;

struct Interval {
    double from = 0.0, to = 0.0;
};

/// A line the plane is cut along: a line of walls, or the end of the seen floor.
struct CutLine {
    double position = 0.0, half_thickness = 0.0;
    std::vector<Interval> covered;  // where a wall or a closed door stands
};

/// The plane cut into rectangles, the tiles: tile (i, j) lies between x_lines i and i + 1, and
/// between y_lines j and j + 1.
struct Tiles {
    std::vector<CutLine> x_lines, y_lines;  // of constant x and of constant y, by position
    GridShape shape;                        // one cell per tile, for the grid helpers

    std::size_t count() const {
        return static_cast<std::size_t>(shape.width) * static_cast<std::size_t>(shape.height);
    }

    // call it after adding lines: it puts them in order and counts the tiles again
    void update_shape() {
        for (std::vector<CutLine>* lines : {&x_lines, &y_lines}) {
            std::sort(lines->begin(), lines->end(),
                      [](const CutLine& a, const CutLine& b) { return a.position < b.position; });
        }
        shape.width = static_cast<int>(x_lines.size()) - 1;
        shape.height = static_cast<int>(y_lines.size()) - 1;
    }
};

/// One side of a tile, walked with the tile on the left.
struct Side {
    const CutLine& line;
    double from, to;            // extent along the line
    Eigen::Vector2i neighbour;  // the tile across it, maybe past the last one
};

enum Heading { kEast, kNorth, kWest, kSouth };  // each one a left turn from the one before
constexpr std::array<Heading, 4> kHeadings = {kEast, kNorth, kWest, kSouth};

Heading left_of(Heading heading) { return kHeadings[(heading + 1) % 4]; }
Heading right_of(Heading heading) { return kHeadings[(heading + 3) % 4]; }

// walking east with the tile on the left follows its lower side, and so on around it
Side side_of(const Tiles& tiles, const Eigen::Vector2i& tile, Heading heading) {
    const auto i = static_cast<std::size_t>(tile.x()), j = static_cast<std::size_t>(tile.y());
    const std::vector<CutLine>&xs = tiles.x_lines, &ys = tiles.y_lines;
    const double x0 = xs[i].position, x1 = xs[i + 1].position;
    const double y0 = ys[j].position, y1 = ys[j + 1].position;
    switch (heading) {
        case kEast:
            return {ys[j], x0, x1, tile - Eigen::Vector2i::UnitY()};
        case kNorth:
            return {xs[i + 1], y0, y1, tile + Eigen::Vector2i::UnitX()};
        case kWest:
            return {ys[j + 1], x0, x1, tile + Eigen::Vector2i::UnitY()};
        default:
            return {xs[i], y0, y1, tile - Eigen::Vector2i::UnitX()};
    }
}

/// Metres of the side with neither a wall nor a closed door on it.
double opening_on(const Side& side) {
    double opening = side.to - side.from;
    for (const Interval& wall : side.line.covered) {
        opening -= std::max(0.0, std::min(side.to, wall.to) - std::max(side.from, wall.from));
    }
    return opening > kRoundingMargin ? opening : 0.0;
}

std::vector<CutLine> wall_lines(std::vector<WallBox> walls, Axis axis, const WallParams& p) {
    std::sort(walls.begin(), walls.end(),
              [](const WallBox& a, const WallBox& b) { return a.from < b.from; });
    std::vector<CutLine> lines;
    for (const WallBox& wall : walls) {
        if (wall.axis != axis) continue;
        const double half = wall.thickness / 2.0;
        auto line = std::find_if(lines.begin(), lines.end(), [&](const CutLine& l) {
            return std::abs(l.position - wall.center) <= l.half_thickness + half;
        });
        if (line == lines.end()) line = lines.insert(lines.end(), {wall.center, half, {}});
        std::vector<Interval>& covered = line->covered;
        // two pieces of one line with a short gap between them: a door, closed
        if (!covered.empty() && wall.from - covered.back().to <= p.door_max + kRoundingMargin) {
            covered.back().to = std::max(covered.back().to, wall.to);
        } else {
            covered.push_back({wall.from, wall.to});
        }
    }
    // a wall that stops just short of the next line leaves no opening there
    for (CutLine& line : lines) {
        for (Interval& wall : line.covered) {
            wall.from -= p.min_gap;
            wall.to += p.min_gap;
        }
    }
    return lines;
}

// where no wall stands past the seen floor, the end of the floor is the only limit known
void add_floor_ends(std::vector<CutLine>& lines, const Interval& floor, double min_gap) {
    const auto is_past_start = [&](const CutLine& l) { return l.position <= floor.from + min_gap; };
    const auto is_past_end = [&](const CutLine& l) { return l.position >= floor.to - min_gap; };
    const bool is_start_open = std::none_of(lines.begin(), lines.end(), is_past_start);
    const bool is_end_open = std::none_of(lines.begin(), lines.end(), is_past_end);
    if (is_start_open) lines.push_back({floor.from, 0.0, {}});
    if (is_end_open) lines.push_back({floor.to, 0.0, {}});
}

/// The ground under a box of cells, in metres.
Eigen::AlignedBox2d box_of_cells(const Grid& grid, const Eigen::AlignedBox2i& cells) {
    const Eigen::Vector2i past_last = cells.max() + Eigen::Vector2i::Ones();
    return {grid.origin + grid.cell * cells.min().cast<double>(),
            grid.origin + grid.cell * past_last.cast<double>()};
}

Tiles cut_plane(const std::vector<WallBox>& walls, const Grid& grid, const FreeSpace& space,
                const WallParams& p) {
    Eigen::AlignedBox2i floor_cells;
    for (std::size_t i = 0; i < space.zone_of_cell.size(); ++i) {
        if (space.zone_of_cell[i] != 0) floor_cells.extend(coordinates_of(grid, i));
    }
    Tiles tiles;
    if (floor_cells.isEmpty()) return tiles;

    const Eigen::AlignedBox2d floor = box_of_cells(grid, floor_cells);
    tiles.x_lines = wall_lines(walls, Axis::X, p);
    tiles.y_lines = wall_lines(walls, Axis::Y, p);
    add_floor_ends(tiles.x_lines, {floor.min().x(), floor.max().x()}, p.min_gap);
    add_floor_ends(tiles.y_lines, {floor.min().y(), floor.max().y()}, p.min_gap);
    tiles.update_shape();
    return tiles;
}

/// Column x and row y of the tile at a position; may lie past the first or last tile.
Eigen::Vector2i tile_at(const Tiles& tiles, const Eigen::Vector2d& position) {
    const auto slot = [](const std::vector<CutLine>& lines, double value) {
        const auto next =
            std::upper_bound(lines.begin(), lines.end(), value,
                             [](double v, const CutLine& line) { return v < line.position; });
        return static_cast<int>(next - lines.begin()) - 1;
    };
    return {slot(tiles.x_lines, position.x()), slot(tiles.y_lines, position.y())};
}

/// The seen floor on one tile.
struct TileFloor {
    std::size_t num_cells = 0;
    Eigen::AlignedBox2i cells;
};

std::vector<TileFloor> floor_on_tiles(const Tiles& tiles, const Grid& grid,
                                      const FreeSpace& space) {
    std::vector<TileFloor> floor(tiles.count());
    for (std::size_t i = 0; i < space.zone_of_cell.size(); ++i) {
        if (space.zone_of_cell[i] == 0) continue;
        const Eigen::Vector2i cell = coordinates_of(grid, i);
        const Eigen::Vector2d middle =
            grid.origin + grid.cell * (cell.cast<double>() + Eigen::Vector2d::Constant(0.5));
        const Eigen::Vector2i tile = tile_at(tiles, middle);
        if (!is_in_grid(tiles.shape, tile.x(), tile.y())) continue;
        TileFloor& on_tile = floor[at(tiles.shape, tile.x(), tile.y())];
        ++on_tile.num_cells;
        on_tile.cells.extend(cell);
    }
    return floor;
}

// a tile whose floor ends well before a side with no wall on it: the room may end there too,
// unless walls run on past the floor on both flanks, as furniture then hides the rest
void cut_at_floor_ends(Tiles& tiles, const Grid& grid, const std::vector<TileFloor>& floor,
                       double min_gap) {
    std::vector<double> x_ends, y_ends;
    for (std::size_t i = 0; i < floor.size(); ++i) {
        if (floor[i].num_cells == 0) continue;
        const Eigen::AlignedBox2d box = box_of_cells(grid, floor[i].cells);
        const std::array<double, 4> floor_ends = {box.min().y(), box.max().x(), box.max().y(),
                                                  box.min().x()};
        const Eigen::Vector2i tile = coordinates_of(tiles.shape, i);
        for (const Heading heading : kHeadings) {
            const Side side = side_of(tiles, tile, heading);
            if (opening_on(side) == 0.0) continue;
            const double floor_end = floor_ends[heading];
            const auto is_walled_past_floor = [&](Heading flank_heading) {
                Side flank = side_of(tiles, tile, flank_heading);
                flank.from = std::min(floor_end, side.line.position);
                flank.to = std::max(floor_end, side.line.position);
                return opening_on(flank) < (flank.to - flank.from) / 2.0;
            };
            if (std::abs(side.line.position - floor_end) <= kFurnitureDepth &&
                is_walled_past_floor(left_of(heading)) && is_walled_past_floor(right_of(heading))) {
                continue;
            }
            const bool is_horizontal = heading == kEast || heading == kWest;
            (is_horizontal ? y_ends : x_ends).push_back(floor_end);
        }
    }
    const auto add = [&](std::vector<CutLine>& lines, const std::vector<double>& ends) {
        for (const double end : ends) {
            const bool is_near_line = std::any_of(
                lines.begin(), lines.end(),
                [&](const CutLine& l) { return std::abs(l.position - end) <= min_gap; });
            if (!is_near_line) lines.push_back({end, 0.0, {}});
        }
    };
    add(tiles.x_lines, x_ends);
    add(tiles.y_lines, y_ends);
    tiles.update_shape();
}

// a tile is inside when its floor was seen; an outline with no wall on it is paid for, so
// the cut runs along the walls wherever it can
std::vector<bool> choose_inside_tiles(const Tiles& tiles, const std::vector<TileFloor>& floor,
                                      double cell_area) {
    std::vector<double> inside_cost(tiles.count()), outside_cost(tiles.count());
    std::vector<ItemPair> pairs;
    for (std::size_t index = 0; index < tiles.count(); ++index) {
        const Eigen::Vector2i tile = coordinates_of(tiles.shape, index);
        const Side lower = side_of(tiles, tile, kEast), right = side_of(tiles, tile, kNorth);
        const double area = (lower.to - lower.from) * (right.to - right.from);
        const double seen = static_cast<double>(floor[index].num_cells) * cell_area;
        outside_cost[index] = seen;
        inside_cost[index] = kUnseenFloorCost * std::max(0.0, area - seen);
        for (const Heading heading : kHeadings) {
            const Side side = side_of(tiles, tile, heading);
            const double cost = kMissingWallCost * opening_on(side);
            if (!is_in_grid(tiles.shape, side.neighbour.x(), side.neighbour.y())) {
                inside_cost[index] += cost;  // past the last line everything is outside
            } else if (heading == kEast || heading == kNorth) {  // each pair once
                pairs.push_back(
                    {index, at(tiles.shape, side.neighbour.x(), side.neighbour.y()), cost});
            }
        }
    }
    return find_inside(inside_cost, outside_cost, pairs);
}

/// Gives room k the inside tiles reached from start, through sides with an opening.
void join_tiles(const Tiles& tiles, const std::vector<bool>& is_inside, std::size_t start, int k,
                std::vector<int>& room_of_tile) {
    room_of_tile[start] = k;
    std::queue<std::size_t> to_visit;
    to_visit.push(start);
    bfs(tiles.shape, std::move(to_visit), [&](std::size_t from, std::size_t to) {
        if (!is_inside[to] || room_of_tile[to] != 0) return false;
        const Eigen::Vector2i tile = coordinates_of(tiles.shape, from);
        const Eigen::Vector2i neighbour = coordinates_of(tiles.shape, to);
        for (const Heading heading : kHeadings) {
            const Side side = side_of(tiles, tile, heading);
            if (side.neighbour == neighbour && opening_on(side) == 0.0) return false;
        }
        room_of_tile[to] = k;
        return true;
    });
}

/// The outline of the tiles of room k, counter-clockwise from its lower-left corner, on the
/// room side of the walls. A hole in the room is left out.
struct Outline {
    std::vector<Eigen::Vector2d> corners;
    bool is_covered = true;  // walls and doors all the way round
};

Outline trace_outline(const Tiles& tiles, const std::vector<int>& room_of_tile, int k) {
    const auto is_in_room = [&](const Eigen::Vector2i& tile) {
        return is_in_grid(tiles.shape, tile.x(), tile.y()) &&
               room_of_tile[at(tiles.shape, tile.x(), tile.y())] == k;
    };
    // the leftmost column, its lowest tile: its lower-left corner is on the outline
    Eigen::Vector2i start(tiles.shape.width, tiles.shape.height);
    for (std::size_t i = 0; i < room_of_tile.size(); ++i) {
        const Eigen::Vector2i tile = coordinates_of(tiles.shape, i);
        if (room_of_tile[i] == k &&
            std::make_pair(tile.x(), tile.y()) < std::make_pair(start.x(), start.y())) {
            start = tile;
        }
    }

    // the wall face on the room side, for a walk in this heading
    const auto face = [](const CutLine& line, Heading heading) {
        const bool is_room_past_line = heading == kEast || heading == kSouth;
        return line.position + (is_room_past_line ? line.half_thickness : -line.half_thickness);
    };
    Outline outline;
    Eigen::Vector2i tile = start;
    Heading heading = kEast;
    do {
        const Side side = side_of(tiles, tile, heading);
        if (opening_on(side) > 0.0) outline.is_covered = false;
        const Eigen::Vector2i ahead = side_of(tiles, tile, left_of(heading)).neighbour;
        const Eigen::Vector2i ahead_right = ahead + (side.neighbour - tile);
        Heading next = heading;
        if (is_in_room(ahead_right)) {
            tile = ahead_right;
            next = right_of(heading);
        } else if (is_in_room(ahead)) {
            tile = ahead;
        } else {
            next = left_of(heading);
        }
        if (next != heading) {
            // a corner at the end of this side: where its face meets the next one
            const double this_face = face(side.line, heading);
            const double next_face = face(side_of(tiles, tile, next).line, next);
            const bool is_horizontal = heading == kEast || heading == kWest;
            outline.corners.push_back(is_horizontal ? Eigen::Vector2d(next_face, this_face)
                                                    : Eigen::Vector2d(this_face, next_face));
        }
        heading = next;
    } while (tile != start || heading != kEast);
    std::rotate(outline.corners.rbegin(), outline.corners.rbegin() + 1, outline.corners.rend());
    return outline;
}

double area_of(const std::vector<Eigen::Vector2d>& polygon) {
    double twice_area = 0.0;
    for (std::size_t i = 0; i < polygon.size(); ++i) {
        const Eigen::Vector2d& a = polygon[i];
        const Eigen::Vector2d& b = polygon[(i + 1) % polygon.size()];
        twice_area += a.x() * b.y() - b.x() * a.y();
    }
    return twice_area / 2.0;
}

// the face on the room side lies within wall_touch_distance of the side a-b of the outline, and
// the wall runs along that side
bool touches(const WallBox& w, const Eigen::Vector2d& a, const Eigen::Vector2d& b, double d) {
    const Axis axis = a.x() == b.x() ? Axis::X : Axis::Y;
    if (w.axis != axis) return false;
    const double a_along = along_of(axis, a.x(), a.y()), b_along = along_of(axis, b.x(), b.y());
    if (std::min(w.to, std::max(a_along, b_along)) - std::max(w.from, std::min(a_along, b_along)) <=
        kRoundingMargin) {
        return false;
    }
    // counter-clockwise: the room is above a side that goes right, and left of one that goes up
    const bool is_room_past_wall = axis == Axis::X ? b.y() < a.y() : b.x() > a.x();
    const double face = w.center + (is_room_past_wall ? w.thickness : -w.thickness) / 2.0;
    return std::abs(face - normal_of(axis, a.x(), a.y())) <= d + kRoundingMargin;
}

std::vector<std::string> walls_around(const std::vector<Eigen::Vector2d>& outline,
                                      const std::vector<WallBox>& walls, double touch_distance) {
    std::vector<std::string> wall_ids;
    for (const WallBox& wall : walls) {
        for (std::size_t i = 0; i < outline.size(); ++i) {
            const Eigen::Vector2d& next = outline[(i + 1) % outline.size()];
            if (!touches(wall, outline[i], next, touch_distance)) continue;
            wall_ids.push_back(wall.id);
            break;
        }
    }
    return wall_ids;
}

}  // namespace

// cut the plane along the wall lines, choose the tiles that are inside with a min cut, then
// join the inside tiles with no wall between them
std::vector<Room> find_rooms(const std::vector<WallBox>& walls, const Grid& grid,
                             const FreeSpace& space, const Trajectory& aligned_traj,
                             const WallParams& wall_params, const RoomParams& room_params) {
    Tiles tiles = cut_plane(walls, grid, space, wall_params);
    if (tiles.count() == 0) return {};
    cut_at_floor_ends(tiles, grid, floor_on_tiles(tiles, grid, space), wall_params.min_gap);
    const std::vector<bool> is_inside =
        choose_inside_tiles(tiles, floor_on_tiles(tiles, grid, space), grid.cell * grid.cell);

    std::vector<Room> out;
    std::vector<int> room_of_tile(tiles.count(), 0);
    int k = 0;
    for (const Pose& pose : aligned_traj) {
        const Eigen::Vector2i start = tile_at(tiles, pose.position.head<2>());
        if (!is_in_grid(tiles.shape, start.x(), start.y())) continue;
        const std::size_t start_index = at(tiles.shape, start.x(), start.y());
        if (!is_inside[start_index] || room_of_tile[start_index] != 0) continue;

        join_tiles(tiles, is_inside, start_index, ++k, room_of_tile);
        Outline outline = trace_outline(tiles, room_of_tile, k);
        if (area_of(outline.corners) < room_params.min_area) continue;
        Room r;
        r.closed = outline.is_covered;
        r.outline = std::move(outline.corners);
        r.wall_ids = walls_around(r.outline, walls, room_params.wall_touch_distance);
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
