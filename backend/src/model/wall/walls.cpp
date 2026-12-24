#include "vcortex/model/wall/walls.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <tuple>
#include <utility>

#include <Eigen/Geometry>

#include "vcortex/model/geometry/vectors.hpp"

namespace vcortex {

namespace {

// one wall seen from two rooms gives two faces this far apart (5 cm cells, 5-35 cm walls)
constexpr double kPairMin = 0.05;
constexpr double kPairMax = 0.35;

double piece_length(const WallBox& piece) { return piece.to - piece.from; }

/// Index of the side in sides that is the other face of the wall behind side, or sides.size():
/// a side of the same axis facing back, kPairMin to kPairMax behind side's face, overlapping it.
/// The nearest wins.
std::size_t find_other_face(const OutlineSide& side, const std::vector<OutlineSide>& sides,
                            const std::vector<bool>& is_paired) {
    std::size_t other_face = sides.size();
    double nearest_distance = std::numeric_limits<double>::max();
    for (std::size_t j = 0; j < sides.size(); ++j) {
        const OutlineSide& other = sides[j];
        if (is_paired[j] || other.direction.axis != side.direction.axis ||
            other.direction.outward != -side.direction.outward ||
            !overlaps(side.from, side.to, other.from, other.to)) {
            continue;
        }
        const double distance = (other.face - side.face) * side.direction.outward;
        if (distance < kPairMin - kRoundingMargin || distance > kPairMax + kRoundingMargin)
            continue;
        if (distance < nearest_distance) {
            nearest_distance = distance;
            other_face = j;
        }
    }
    return other_face;
}

/// One piece per wall: two faces of one wall between two rooms make one piece as thick as their
/// distance; a side alone makes a piece wall_thickness thick, half of it behind the face.
std::vector<WallBox> make_pieces(const std::vector<OutlineSide>& sides, double wall_thickness) {
    std::vector<WallBox> pieces;
    std::vector<bool> is_paired(sides.size(), false);
    for (std::size_t i = 0; i < sides.size(); ++i) {
        if (is_paired[i]) continue;
        is_paired[i] = true;
        const OutlineSide& side = sides[i];
        WallBox piece;
        piece.axis = side.direction.axis;
        const std::size_t other_face = find_other_face(side, sides, is_paired);
        if (other_face < sides.size()) {
            is_paired[other_face] = true;
            const OutlineSide& other = sides[other_face];
            piece.center = (side.face + other.face) / 2.0;
            piece.thickness = std::abs(other.face - side.face);
            piece.from = std::min(side.from, other.from);
            piece.to = std::max(side.to, other.to);
        } else {
            piece.center = side.face + side.direction.outward * wall_thickness / 2.0;
            piece.thickness = wall_thickness;
            piece.from = side.from;
            piece.to = side.to;
        }
        pieces.push_back(piece);
    }
    return pieces;
}

/// The pieces split into lines: the longest piece left opens a line, and every piece left with
/// its axis, and its center within collinear_tolerance of the longest's, joins it.
/// The longest leads because it was seen over the most metres: a short stray piece never
/// decides where a line is, and a chain of pieces each near the next never grows past it.
std::vector<std::vector<WallBox>> group_into_lines(std::vector<WallBox> pieces,
                                                   double collinear_tolerance) {
    std::stable_sort(pieces.begin(), pieces.end(), [](const WallBox& a, const WallBox& b) {
        return piece_length(a) > piece_length(b);
    });
    std::vector<std::vector<WallBox>> lines;
    std::vector<bool> is_grouped(pieces.size(), false);
    for (std::size_t i = 0; i < pieces.size(); ++i) {
        if (is_grouped[i]) continue;
        const WallBox& longest = pieces[i];
        std::vector<WallBox> line;
        for (std::size_t j = i; j < pieces.size(); ++j) {
            const WallBox& piece = pieces[j];
            if (is_grouped[j] || piece.axis != longest.axis ||
                std::abs(piece.center - longest.center) > collinear_tolerance + kRoundingMargin) {
                continue;
            }
            is_grouped[j] = true;
            line.push_back(piece);
        }
        lines.push_back(std::move(line));
    }
    return lines;
}

/// Joins the pieces of each line across gaps up to min_gap into one wall; center and thickness
/// become the means weighted by length.
std::vector<WallBox> join_collinear(std::vector<WallBox> pieces, const WallParams& p) {
    std::vector<WallBox> out;
    for (std::vector<WallBox>& line : group_into_lines(std::move(pieces), p.collinear_tolerance)) {
        std::sort(line.begin(), line.end(),
                  [](const WallBox& a, const WallBox& b) { return a.from < b.from; });
        WallBox cur = line.front();
        double weight = piece_length(cur);
        double center_sum = cur.center * weight, thick_sum = cur.thickness * weight;
        auto flush = [&] {
            if (weight > 0.0) {
                cur.center = center_sum / weight;
                cur.thickness = thick_sum / weight;
            }
            out.push_back(cur);
        };
        for (std::size_t k = 1; k < line.size(); ++k) {
            const WallBox& n = line[k];
            // merging the close pieces
            if (n.from - cur.to <= p.min_gap + kRoundingMargin) {
                cur.to = std::max(cur.to, n.to);
                const double nw = piece_length(n);
                center_sum += n.center * nw;
                thick_sum += n.thickness * nw;
                weight += nw;
            } else {
                // longer gaps stay open: doors, or wall never seen
                flush();
                cur = n;
                weight = piece_length(n);
                center_sum = n.center * weight;
                thick_sum = n.thickness * weight;
            }
        }
        flush();
    }
    return out;
}

/// Closes corners of wall pieces by snapping their ends to the centerline of a perpendicular wall
/// within corner_gap, extending or trimming them as needed. Each end snaps only to walls on its
/// own half of the piece, so a short piece never has both ends on one wall and no length left.
// NOLINTNEXTLINE(readability-function-cognitive-complexity)
void close_corners(std::vector<WallBox>& walls, const WallParams& p) {
    const std::vector<WallBox> before = walls;
    for (WallBox& w : walls) {
        const double middle = (w.from + w.to) / 2.0;
        for (double* end : {&w.from, &w.to}) {
            double best = std::numeric_limits<double>::max();
            for (const WallBox& q : before) {
                if (q.axis == w.axis || w.center < q.from - p.corner_gap ||
                    w.center > q.to + p.corner_gap) {
                    continue;
                }
                if (end == &w.from ? q.center >= middle : q.center <= middle) continue;
                const double d = std::abs(q.center - *end);
                if (d <= p.corner_gap + kRoundingMargin && d < std::abs(best - *end))
                    best = q.center;
            }
            if (best != std::numeric_limits<double>::max()) *end = best;
        }
    }
}

// true when a point lies beyond a side of this axis whose span holds its position along the wall;
// a negative margin only counts points more than -margin past the face
bool is_out_outline_side(Axis axis, double normal_coordinate, double along_coordinate,
                         const std::vector<OutlineSide>& outline, double margin) {
    for (const OutlineSide& side : outline) {
        if (side.direction.axis != axis || along_coordinate < side.from ||
            along_coordinate > side.to) {
            continue;
        }
        const double depth_beyond_face = (normal_coordinate - side.face) * side.direction.outward;
        if (depth_beyond_face > -margin) return true;
    }
    return false;
}

// the box around every side's ends, grown by clearance; empty for an empty outline
Eigen::AlignedBox2d find_outline_box(const std::vector<OutlineSide>& outline, double clearance) {
    Eigen::AlignedBox2d box;
    for (const OutlineSide& side : outline) {
        for (const double along : {side.from, side.to}) {
            box.extend(side.direction.axis == Axis::X ? Eigen::Vector2d{side.face, along}
                                                      : Eigen::Vector2d{along, side.face});
        }
    }
    const Eigen::Vector2d grow = Eigen::Vector2d::Constant(clearance);
    return {box.min() - grow, box.max() + grow};
}

// inside when within the outline's box, already grown by clearance, and past no side by more
// than it; the box catches points past a corner, where no side faces them
bool is_inside_any_outline(double x, double y,
                           const std::vector<std::vector<OutlineSide>>& room_outlines,
                           const std::vector<Eigen::AlignedBox2d>& outline_boxes,
                           double clearance) {
    for (std::size_t i = 0; i < room_outlines.size(); ++i) {
        if (outline_boxes[i].contains(Eigen::Vector2d{x, y}) &&
            !is_out_outline_side(Axis::X, x, y, room_outlines[i], -clearance) &&
            !is_out_outline_side(Axis::Y, y, x, room_outlines[i], -clearance)) {
            return true;
        }
    }
    return false;
}

/// Distance from a point to the wall body, a box thickness wide; 0 inside it. Exact up to
/// max_distance; past it, some value above max_distance, so a far wall skips the hypot.
double distance_from_point_to_wall(double x, double y, const WallBox& w, double max_distance) {
    const double dn =
        std::max(0.0, std::abs(normal_of(w.axis, x, y) - w.center) - w.thickness / 2.0);
    // hypot(dn, du) >= dn
    if (dn > max_distance) return dn;
    const double u = along_of(w.axis, x, y);
    const double du = std::max({0.0, w.from - u, u - w.to});
    return std::hypot(dn, du);
}

}  // namespace

WallsAndFurniture find_walls(const std::vector<std::vector<OutlineSide>>& room_outlines,
                             const std::vector<LidarPoint>& aligned, const Plane& floor,
                             double band_lo, double band_hi, const WallParams& p) {
    std::vector<OutlineSide> sides;
    std::vector<Eigen::AlignedBox2d> outline_boxes;
    for (const std::vector<OutlineSide>& outline : room_outlines) {
        sides.insert(sides.end(), outline.begin(), outline.end());
        outline_boxes.push_back(find_outline_box(outline, p.object_clearance));
    }
    WallsAndFurniture out;
    std::vector<WallBox>& walls = out.walls;
    walls = join_collinear(make_pieces(sides, p.thickness), p);
    close_corners(walls, p);
    std::sort(walls.begin(), walls.end(), [](const WallBox& a, const WallBox& b) {
        return std::tie(a.axis, a.center, a.from) < std::tie(b.axis, b.center, b.from);
    });
    for (std::size_t i = 0; i < walls.size(); ++i) walls[i].id = "wall-" + std::to_string(i + 1);

    // band points near a wall body count for that wall; the rest inside a room are furniture
    for (const LidarPoint& pt : aligned) {
        const double h = height_above(floor, pt);
        if (h < band_lo || h >= band_hi) continue;
        std::size_t nearest = walls.size();
        double nearest_d = p.object_clearance + kRoundingMargin;
        for (std::size_t i = 0; i < walls.size(); ++i) {
            const double d =
                distance_from_point_to_wall(pt.position.x(), pt.position.y(), walls[i], nearest_d);
            if (d <= nearest_d) {
                nearest = i;
                nearest_d = d;
            }
        }
        if (nearest < walls.size()) {
            ++walls[nearest].num_points;
        } else if (is_inside_any_outline(pt.position.x(), pt.position.y(), room_outlines,
                                         outline_boxes, p.object_clearance)) {
            out.furniture_points.push_back(pt);
        }
    }
    return out;
}

}  // namespace vcortex
