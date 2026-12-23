#include <doctest/doctest.h>

#include <string>
#include <vector>

#include "vcortex/model/rooms.hpp"

namespace vcortex {
namespace {

constexpr double kWallThicknessMetres = 0.10;

/// A wall of constant x (Axis::X) or constant y (Axis::Y), at center.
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

/// 5 cm cells with half a metre spare around the two rooms.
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

const Trajectory kWalkedBothRooms = {pose_at(1.5, 2.0), pose_at(4.5, 2.0)};
constexpr double kDoorMaxMetres = 1.2;

std::vector<Room> find_two_rooms(const std::vector<WallBox>& walls, const Trajectory& poses,
                                 const RoomParams& parameters = RoomParams{}) {
    return find_rooms(walls, grid_around_two_rooms(), poses, kDoorMaxMetres, parameters);
}

}  // namespace

TEST_CASE("two rooms with a 0.9 m door give 2 closed rooms") {
    const std::vector<Room> rooms = find_two_rooms(two_rooms_with_door(0.9), kWalkedBothRooms);

    REQUIRE(rooms.size() == 2);
    CHECK(rooms[0].id == "room-1");
    CHECK(rooms[1].id == "room-2");
    CHECK(rooms[0].closed);
    CHECK(rooms[1].closed);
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
    CHECK(rooms[0].closed);
    CHECK(rooms[0].outline[2].x() == doctest::Approx(5.95));
}

TEST_CASE("a room with a missing wall is open") {
    std::vector<WallBox> walls = two_rooms_with_door(0.9);
    walls.erase(walls.begin() + 3);  // the right wall

    const std::vector<Room> rooms = find_two_rooms(walls, kWalkedBothRooms);

    // the open room floods out around the house, so its box starts at the grid edge and
    // sorts first
    REQUIRE(rooms.size() == 2);
    CHECK_FALSE(rooms[0].closed);
    CHECK(rooms[0].outline[0].x() == doctest::Approx(-0.5));
    CHECK(rooms[1].closed);
    CHECK(rooms[1].outline[0].x() == doctest::Approx(0.05));
}

TEST_CASE("room ids follow the lower-left corner, not the order the robot walked") {
    const Trajectory right_room_first = {pose_at(4.5, 2.0), pose_at(1.5, 2.0)};

    const std::vector<Room> rooms = find_two_rooms(two_rooms_with_door(0.9), right_room_first);

    REQUIRE(rooms.size() == 2);
    CHECK(rooms[0].id == "room-1");
    CHECK(rooms[0].outline[0].x() == doctest::Approx(0.05));
}

TEST_CASE("a pose on a wall and a pose outside the grid find no room") {
    const Trajectory off_the_floor = {pose_at(3.0, 1.0), pose_at(20.0, 20.0)};

    CHECK(find_two_rooms(two_rooms_with_door(0.9), off_the_floor).empty());
}

TEST_CASE("a fill smaller than min_area is not a room") {
    RoomParams parameters;
    parameters.min_area = 12.0;  // each room holds 2.9 x 3.9 = 11.31 m2

    CHECK(find_two_rooms(two_rooms_with_door(0.9), kWalkedBothRooms, parameters).empty());
}

}  // namespace vcortex
