#include <doctest/doctest.h>

#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "shipped_settings.hpp"
#include "vcortex/model/geometry/grids.hpp"
#include "vcortex/model/rooms.hpp"

namespace vcortex {
namespace {

constexpr double kWallThicknessMetres = 0.10;

WallBox wall_at(const std::string& id, Axis axis, double center, double from, double to) {
    WallBox wall;
    wall.id = id;
    wall.axis = axis;
    wall.center = center;
    wall.thickness = kWallThicknessMetres;
    wall.from = from;
    wall.to = to;
    return wall;
}

/// Two 3 x 4 m rooms side by side, x from 0 to 6 m; the middle wall at x = 3 m has a door
/// from y = 1.5 m up to y = 1.5 m + door_width.
std::vector<WallBox> two_rooms_with_door(double door_width_metres) {
    return {
        wall_at("bottom", Axis::Y, 0.0, 0.0, 6.0),
        wall_at("top", Axis::Y, 4.0, 0.0, 6.0),
        wall_at("left", Axis::X, 0.0, 0.0, 4.0),
        wall_at("right", Axis::X, 6.0, 0.0, 4.0),
        wall_at("middle-low", Axis::X, 3.0, 0.0, 1.5),
        wall_at("middle-high", Axis::X, 3.0, 1.5 + door_width_metres, 4.0),
    };
}

Grid grid_around_two_rooms() {
    Grid grid;
    grid.cell = 0.05;
    grid.origin = {-0.5, -0.5};
    grid.width = 140;
    grid.height = 100;
    return grid;
}

Pose pose_at(double x, double y) {
    Pose pose;
    pose.position = {x, y, 0.0};
    return pose;
}

Eigen::AlignedBox2d floor_from(double x0, double y0, double x1, double y1) {
    return {Eigen::Vector2d(x0, y0), Eigen::Vector2d(x1, y1)};
}

FreeSpace seen_floor(const Grid& grid, const std::vector<Eigen::AlignedBox2d>& boxes) {
    FreeSpace space;
    space.zone_count = 1;
    space.zone_of_cell.assign(
        static_cast<std::size_t>(grid.width) * static_cast<std::size_t>(grid.height), 0);
    for (std::size_t i = 0; i < space.zone_of_cell.size(); ++i) {
        const Eigen::Vector2d middle =
            grid.origin +
            grid.cell * (coordinates_of(grid, i).cast<double>() + Eigen::Vector2d(0.5, 0.5));
        for (const Eigen::AlignedBox2d& box : boxes) {
            if (box.contains(middle)) space.zone_of_cell[i] = 1;
        }
    }
    return space;
}

const Trajectory kWalkedBothRooms = {pose_at(1.5, 2.0), pose_at(4.5, 2.0)};
constexpr double kDoorMaxMetres = 1.2;

std::vector<Room> find_rooms_on(const std::vector<Eigen::AlignedBox2d>& floor,
                                const std::vector<WallBox>& walls, const Trajectory& poses,
                                const RoomParams& parameters = test::shipped_settings().rooms) {
    WallParams wall_parameters = test::shipped_settings().walls;
    wall_parameters.door_max = kDoorMaxMetres;
    const Grid grid = grid_around_two_rooms();
    return find_rooms(walls, grid, seen_floor(grid, floor), poses, wall_parameters, parameters);
}

std::vector<Room> find_two_rooms(const std::vector<WallBox>& walls, const Trajectory& poses,
                                 const RoomParams& parameters = test::shipped_settings().rooms) {
    return find_rooms_on({floor_from(0.05, 0.05, 5.95, 3.95)}, walls, poses, parameters);
}

std::vector<WallBox> l_shaped_walls() {
    return {
        wall_at("bottom", Axis::Y, 0.0, 0.0, 6.0),      wall_at("left", Axis::X, 0.0, 0.0, 4.0),
        wall_at("right", Axis::X, 6.0, 0.0, 2.0),       wall_at("top", Axis::Y, 4.0, 0.0, 3.0),
        wall_at("inner-right", Axis::Y, 2.0, 3.0, 6.0), wall_at("inner-up", Axis::X, 3.0, 2.0, 4.0),
    };
}

const std::vector<Eigen::AlignedBox2d> kLShapedFloor = {floor_from(0.05, 0.05, 5.95, 1.95),
                                                        floor_from(0.05, 0.05, 2.95, 3.95)};

void check_outline(const Room& room, const std::vector<Eigen::Vector2d>& expected) {
    REQUIRE(room.outline.size() == expected.size());
    for (std::size_t i = 0; i < expected.size(); ++i) {
        CAPTURE(i);
        CHECK(room.outline[i].x() == doctest::Approx(expected[i].x()));
        CHECK(room.outline[i].y() == doctest::Approx(expected[i].y()));
    }
}

void check_only_gap(const Room& room, const Eigen::Vector2d& start, const Eigen::Vector2d& end) {
    REQUIRE(room.gaps.size() == 1);
    CHECK((room.gaps[0].first - start).norm() < 1e-9);
    CHECK((room.gaps[0].second - end).norm() < 1e-9);
}

}  // namespace

TEST_CASE("two rooms with a 0.9 m door give 2 closed rooms") {
    const std::vector<Room> rooms = find_two_rooms(two_rooms_with_door(0.9), kWalkedBothRooms);

    REQUIRE(rooms.size() == 2);
    CHECK(rooms[0].id == "room-1");
    CHECK(rooms[1].id == "room-2");
    CHECK(rooms[0].closed());
    CHECK(rooms[1].closed());
    // the outline is the inside of the walls, 5 cm in from each wall line
    CHECK(rooms[0].outline[0].x() == doctest::Approx(0.05));
    CHECK(rooms[0].outline[0].y() == doctest::Approx(0.05));
    CHECK(rooms[0].outline[2].x() == doctest::Approx(2.95));
    CHECK(rooms[0].outline[2].y() == doctest::Approx(3.95));
    CHECK(rooms[0].wall_ids ==
          std::vector<std::string>{"bottom", "top", "left", "middle-low", "middle-high"});
    CHECK(rooms[1].wall_ids ==
          std::vector<std::string>{"bottom", "top", "right", "middle-low", "middle-high"});
}

TEST_CASE("a door exactly door_max wide still splits the rooms") {
    CHECK(find_two_rooms(two_rooms_with_door(kDoorMaxMetres), kWalkedBothRooms).size() == 2);
}

TEST_CASE("an opening wider than door_max joins the two rooms into one") {
    const std::vector<Room> rooms = find_two_rooms(two_rooms_with_door(1.5), kWalkedBothRooms);

    REQUIRE(rooms.size() == 1);
    CHECK(rooms[0].closed());
    CHECK(rooms[0].outline[2].x() == doctest::Approx(5.95));
}

TEST_CASE("a room with a missing wall is open") {
    std::vector<WallBox> walls = two_rooms_with_door(0.9);
    walls.erase(walls.begin() + 3);  // the right wall

    const std::vector<Room> rooms = find_two_rooms(walls, kWalkedBothRooms);

    // the open room ends where the seen floor ends
    REQUIRE(rooms.size() == 2);
    CHECK(rooms[0].closed());
    CHECK_FALSE(rooms[1].closed());
    check_outline(rooms[1], {{3.05, 0.05}, {5.95, 0.05}, {5.95, 3.95}, {3.05, 3.95}});
    check_only_gap(rooms[1], {5.95, 0.05}, {5.95, 3.95});
}

TEST_CASE("a wall seen in part leaves a gap where it stops") {
    std::vector<WallBox> walls = two_rooms_with_door(0.9);
    walls[3] = wall_at("right", Axis::X, 6.0, 0.0, 1.5);

    const std::vector<Room> rooms = find_two_rooms(walls, kWalkedBothRooms);

    REQUIRE(rooms.size() == 2);
    // min_gap = 0.3 m past the end of the wall
    check_only_gap(rooms[1], {5.95, 1.8}, {5.95, 3.95});
}

TEST_CASE("a gap stays in one piece where the line of another wall meets it") {
    std::vector<WallBox> walls = two_rooms_with_door(0.9);
    walls.erase(walls.begin() + 3);  // the right wall
    walls.push_back(wall_at("stub", Axis::Y, 2.0, 3.0, 3.5));

    const std::vector<Room> rooms = find_two_rooms(walls, kWalkedBothRooms);

    REQUIRE(rooms.size() == 2);
    check_only_gap(rooms[1], {5.95, 0.05}, {5.95, 3.95});
}

TEST_CASE("an l-shaped room has 6 corners and lists its 6 walls") {
    const std::vector<Room> rooms =
        find_rooms_on(kLShapedFloor, l_shaped_walls(), {pose_at(1.0, 1.0)});

    REQUIRE(rooms.size() == 1);
    CHECK(rooms[0].closed());
    check_outline(
        rooms[0],
        {{0.05, 0.05}, {5.95, 0.05}, {5.95, 1.95}, {2.95, 1.95}, {2.95, 3.95}, {0.05, 3.95}});
    CHECK(rooms[0].wall_ids ==
          std::vector<std::string>{"bottom", "left", "right", "top", "inner-right", "inner-up"});
}

TEST_CASE("an l-shaped room with a missing wall keeps its shape and is open") {
    std::vector<WallBox> walls = l_shaped_walls();
    walls.erase(walls.begin() + 3);  // the top wall

    const std::vector<Room> rooms = find_rooms_on(kLShapedFloor, walls, {pose_at(1.0, 1.0)});

    REQUIRE(rooms.size() == 1);
    CHECK_FALSE(rooms[0].closed());
    CHECK(rooms[0].outline.size() == 6);
}

TEST_CASE("an open room ends with its own floor, not with the taller room next to it") {
    std::vector<WallBox> walls = two_rooms_with_door(0.9);
    walls[1] = wall_at("top", Axis::Y, 4.0, 0.0, 3.0);    // over the left room only
    walls[3] = wall_at("right", Axis::X, 6.0, 0.0, 2.5);  // the right room is 2.5 m deep

    const std::vector<Room> rooms =
        find_rooms_on({floor_from(0.05, 0.05, 2.95, 3.95), floor_from(3.05, 0.05, 5.95, 2.5)},
                      walls, {pose_at(1.5, 2.0), pose_at(4.5, 2.0)});

    REQUIRE(rooms.size() == 2);
    CHECK(rooms[0].closed());
    CHECK_FALSE(rooms[1].closed());
    check_outline(rooms[1], {{3.05, 0.05}, {5.95, 0.05}, {5.95, 2.5}, {3.05, 2.5}});
}

TEST_CASE("hidden floor between two walls stays in an open room") {
    // the bottom wall stops at x = 3.5 m, where a short wall comes up to y = 0.9 m; furniture
    // hides the floor from there to the right wall
    const std::vector<WallBox> walls = {
        wall_at("bottom", Axis::Y, 0.0, 0.0, 3.5), wall_at("top", Axis::Y, 4.0, 0.0, 6.0),
        wall_at("left", Axis::X, 0.0, 0.0, 4.0),   wall_at("right", Axis::X, 6.0, 0.0, 4.0),
        wall_at("short", Axis::X, 3.5, 0.0, 0.9),
    };

    const std::vector<Room> rooms =
        find_rooms_on({floor_from(0.05, 0.05, 3.45, 3.95), floor_from(3.45, 1.3, 5.95, 3.95)},
                      walls, {pose_at(1.0, 1.0)});

    REQUIRE(rooms.size() == 1);
    CHECK_FALSE(rooms[0].closed());
    check_outline(rooms[0], {{0.05, 0.05}, {5.95, 0.05}, {5.95, 3.95}, {0.05, 3.95}});
}

TEST_CASE("floor hidden by furniture stays in the room") {
    // only a strip along the left wall was seen: a third of the room
    const std::vector<Room> rooms = find_rooms_on(
        {floor_from(0.05, 0.05, 2.0, 3.95)},
        {wall_at("bottom", Axis::Y, 0.0, 0.0, 6.0), wall_at("top", Axis::Y, 4.0, 0.0, 6.0),
         wall_at("left", Axis::X, 0.0, 0.0, 4.0), wall_at("right", Axis::X, 6.0, 0.0, 4.0)},
        {pose_at(1.0, 1.0)});

    REQUIRE(rooms.size() == 1);
    CHECK(rooms[0].closed());
    check_outline(rooms[0], {{0.05, 0.05}, {5.95, 0.05}, {5.95, 3.95}, {0.05, 3.95}});
}

TEST_CASE("a room seen through its door but never walked is not returned") {
    const std::vector<Room> rooms = find_two_rooms(two_rooms_with_door(0.9), {pose_at(1.5, 2.0)});

    REQUIRE(rooms.size() == 1);
    CHECK(rooms[0].outline[2].x() == doctest::Approx(2.95));
}

TEST_CASE("a room keeps its id when the robot enters another one") {
    const std::vector<WallBox> walls = two_rooms_with_door(0.9);
    const Pose in_left_room = pose_at(1.5, 2.0), in_right_room = pose_at(4.5, 2.0);

    const std::vector<Room> before = find_two_rooms(walls, {in_right_room});
    const std::vector<Room> after = find_two_rooms(walls, {in_right_room, in_left_room});

    REQUIRE(before.size() == 1);
    REQUIRE(after.size() == 2);
    CHECK(after[0].id == before[0].id);
    CHECK(after[0].outline == before[0].outline);
    CHECK(after[1].id == "room-2");
}

TEST_CASE("a pose outside the walls, or no floor seen, gives no room") {
    CHECK(find_two_rooms(two_rooms_with_door(0.9), {pose_at(20.0, 20.0)}).empty());
    CHECK(find_rooms_on({}, two_rooms_with_door(0.9), kWalkedBothRooms).empty());
}

TEST_CASE("a room smaller than min_area is left out") {
    RoomParams parameters = test::shipped_settings().rooms;
    parameters.min_area = 12.0;  // each room holds 2.9 x 3.9 = 11.31 m2

    CHECK(find_two_rooms(two_rooms_with_door(0.9), kWalkedBothRooms, parameters).empty());
}

}  // namespace vcortex
