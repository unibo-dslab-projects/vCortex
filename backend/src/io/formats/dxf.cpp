#include "vcortex/io/formats/dxf.hpp"

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace vcortex {

namespace {

constexpr const char* kWalls = "WALLS";
constexpr const char* kRooms = "ROOMS";
constexpr const char* kObjects = "OBJECTS";
constexpr double kTextHeightMetres = 0.25;
constexpr const char* kClosedPolyline = "1";
constexpr const char* kUnitMetres = "6";

// ascii dxf is a list of pairs: group code on one line, value on the next
void pair(std::string& out, int code, const std::string& value) {
    out += std::to_string(code);
    out += '\n';
    out += value;
    out += '\n';
}

// millimetres like the twin json; snprintf uses the "C" locale, so the separator is a dot
void pair(std::string& out, int code, double value) {
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.3f", std::round(value * 1000.0) / 1000.0 + 0.0);
    pair(out, code, std::string(buf));
}

// a line break inside a value would shift every following pair
std::string one_line(std::string s) {
    for (char& c : s) {
        if (c == '\n' || c == '\r') c = ' ';
    }
    return s;
}

// r2000 readers (ezdxf, cad programs) refuse entities without their 100 subclass markers
void line(std::string& out, const char* layer, const Eigen::Vector2d& a, const Eigen::Vector2d& b) {
    pair(out, 0, "LINE");
    pair(out, 100, "AcDbEntity");
    pair(out, 8, layer);
    pair(out, 100, "AcDbLine");
    pair(out, 10, a.x());
    pair(out, 20, a.y());
    pair(out, 30, 0.0);
    pair(out, 11, b.x());
    pair(out, 21, b.y());
    pair(out, 31, 0.0);
}

void polyline(std::string& out, const char* layer, const std::vector<Eigen::Vector2d>& vertices) {
    pair(out, 0, "LWPOLYLINE");
    pair(out, 100, "AcDbEntity");
    pair(out, 8, layer);
    pair(out, 100, "AcDbPolyline");
    pair(out, 90, std::to_string(vertices.size()));
    pair(out, 70, kClosedPolyline);
    for (const Eigen::Vector2d& v : vertices) {
        pair(out, 10, v.x());
        pair(out, 20, v.y());
    }
}

// 72 = 1 and 73 = 2 center the text on 11/21; 10/20 must still be there
void text(std::string& out, const char* layer, const Eigen::Vector2d& at, const std::string& s) {
    pair(out, 0, "TEXT");
    pair(out, 100, "AcDbEntity");
    pair(out, 8, layer);
    pair(out, 100, "AcDbText");
    pair(out, 10, at.x());
    pair(out, 20, at.y());
    pair(out, 30, 0.0);
    pair(out, 40, kTextHeightMetres);
    pair(out, 1, one_line(s));
    pair(out, 72, "1");
    pair(out, 11, at.x());
    pair(out, 21, at.y());
    pair(out, 31, 0.0);
    pair(out, 100, "AcDbText");  // TEXT repeats its subclass marker before 73
    pair(out, 73, "2");
}

// both faces plus the two ends, as an architect draws a wall, instead of the centerline alone
void wall(std::string& out, const Wall& w) {
    const Eigen::Vector2d direction = w.end - w.start;
    const double len = std::hypot(direction.x(), direction.y());
    if (!(len > 0.0)) return;  // no direction to offset the faces along
    const Eigen::Vector2d half_normal =
        Eigen::Vector2d(-direction.y(), direction.x()) / len * (w.thickness / 2.0);
    const Eigen::Vector2d s1 = w.start + half_normal, s2 = w.start - half_normal;
    const Eigen::Vector2d e1 = w.end + half_normal, e2 = w.end - half_normal;
    line(out, kWalls, s1, e1);
    line(out, kWalls, s2, e2);
    line(out, kWalls, s1, s2);
    line(out, kWalls, e1, e2);
}

// one line per box side, not a closed polyline: importers that ignore layers read every
// closed polyline as a room
void object(std::string& out, const Object& o) {
    const Eigen::Rotation2Dd turn(o.yaw);
    const Eigen::Vector2d half = o.size / 2.0;
    const Eigen::Vector2d corners[4] = {o.center + turn * Eigen::Vector2d(-half.x(), -half.y()),
                                        o.center + turn * Eigen::Vector2d(half.x(), -half.y()),
                                        o.center + turn * Eigen::Vector2d(half.x(), half.y()),
                                        o.center + turn * Eigen::Vector2d(-half.x(), half.y())};
    for (int i = 0; i < 4; ++i) line(out, kObjects, corners[i], corners[(i + 1) % 4]);
}

// shortcut: the centroid can fall outside a u-shaped or very thin room; pick a point inside it
// when such rooms show up
Eigen::Vector2d centroid(const std::vector<Eigen::Vector2d>& polygon) {
    // from the first corner, not the origin: far from it the products would lose digits
    const Eigen::Vector2d& origin = polygon.front();
    Eigen::Vector2d weighted_sum = Eigen::Vector2d::Zero();
    double twice_area = 0.0;
    for (std::size_t i = 1; i + 1 < polygon.size(); ++i) {
        const Eigen::Vector2d a = polygon[i] - origin, b = polygon[i + 1] - origin;
        const double cross = a.x() * b.y() - b.x() * a.y();
        weighted_sum += cross * (a + b) / 3.0;
        twice_area += cross;
    }
    if (twice_area == 0.0) return origin;
    return origin + weighted_sum / twice_area;
}

void room(std::string& out, const Room& r) {
    if (r.outline.size() < 3) return;
    polyline(out, kRooms, r.outline);
    text(out, kRooms, centroid(r.outline), r.name.value_or(r.id));
}

}  // namespace

// TODO: handles and the TABLES, BLOCKS and OBJECTS sections; ezdxf and the open cad programs
// read the file without them, AutoCAD may not
std::string to_dxf(const ModelResult& result) {
    std::string out;
    pair(out, 0, "SECTION");
    pair(out, 2, "HEADER");
    pair(out, 9, "$ACADVER");
    pair(out, 1, "AC1015");  // r2000, the first version with LWPOLYLINE
    pair(out, 9, "$INSUNITS");
    pair(out, 70, kUnitMetres);
    pair(out, 0, "ENDSEC");

    pair(out, 0, "SECTION");
    pair(out, 2, "ENTITIES");
    for (const Level& level : result.building.levels) {
        for (const Wall& w : level.walls) wall(out, w);
        for (const Room& r : level.rooms) room(out, r);
        for (const Object& o : level.objects) object(out, o);
    }
    pair(out, 0, "ENDSEC");
    pair(out, 0, "EOF");
    return out;
}

}  // namespace vcortex
