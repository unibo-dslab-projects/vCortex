#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <Eigen/Geometry>

#include "first_run.hpp"
#include "floor_drawing.hpp"
#include "shipped_settings.hpp"
#include "vcortex/model/model.hpp"

namespace vcortex {
namespace {

constexpr double kPi = 3.14159265358979323846;

const std::vector<std::string> kRoomWithDesk = {
    "##############################", "#............................#",
    "#............................#", "#....dddddddd................#",
    "#....dddddddd................#", "#....dddddddd................#",
    "#....dddddddd................#", "#....dddddddd................#",
    "#....dddddddd................#", "#............................#",
    "#............................#", "#............................#",
    "#...................P........#", "#............................#",
    "#............................#", "#............................#",
    "#............................#", "#............................#",
    "#............................#", "##############################",
};

// 4.0 x 0.9 m corridor: the door disk fits nowhere in it
const std::vector<std::string> kNarrowCorridor = {
    "##########################################", "#........................................#",
    "#........................................#", "#........................................#",
    "#........................................#", "#...................P....................#",
    "#........................................#", "#........................................#",
    "#........................................#", "#........................................#",
    "##########################################",
};

const std::vector<std::string> kCorridorRoomCorridor = {
    "                          ################################",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "###########################..............................###########################",
    "#..................................................................................#",
    "#..................................................................................#",
    "#..................................................................................#",
    "#..................................................................................#",
    "#...........P............................P............................P............#",
    "#..................................................................................#",
    "#..................................................................................#",
    "#..................................................................................#",
    "#..................................................................................#",
    "###########################..............................###########################",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          ################################",
};

const std::vector<std::string> kCorridorDoorCorridor = {
    "#####################################################",
    "#...................................................#",
    "#...................................................#",
    "#...................................................#",
    "#...................................................#",
    "#...........P.........................P.............#",
    "#...................................................#",
    "#...................................................#",
    "#...................................................#",
    "#.........................#.........................#",
    "#####################################################",
};

const std::vector<std::string> kCorridorRoom = {
    "                          ################################",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "###########################..............................#",
    "#........................................................#",
    "#........................................................#",
    "#........................................................#",
    "#........................................................#",
    "#...........P............................P...............#",
    "#........................................................#",
    "#........................................................#",
    "#........................................................#",
    "#........................................................#",
    "###########################..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          #..............................#",
    "                          ################################",
};

Snapshot snapshot_of(const std::vector<LidarPoint>& points) {
    Snapshot snapshot;
    snapshot.run_id = 7;
    snapshot.seq = 3;
    snapshot.points = points;
    return snapshot;
}

// one side after the other, not x and y: the map may come out turned
bool is_three_by_three(const Room& room) {
    const double first_side_metres = (room.outline[1] - room.outline[0]).norm();
    const double second_side_metres = (room.outline[2] - room.outline[1]).norm();
    return std::abs(first_side_metres - 3.0) < 0.15 && std::abs(second_side_metres - 3.0) < 0.15;
}

// the two_rooms scene with a door to choose, in rows of 0.1 m
std::vector<std::string> two_rooms_with_door(int door_rows) {
    constexpr int kColumns = 83;
    constexpr int kRows = 42;
    constexpr int kMiddleWallColumn = 41;
    constexpr int kPoseRow = 21;
    constexpr int kLeftPoseColumn = 21;
    constexpr int kRightPoseColumn = 62;
    const int door_first_row = (kRows - door_rows) / 2;
    const std::string outer_wall(kColumns, '#');

    std::vector<std::string> rows{outer_wall};
    for (int row = 1; row < kRows - 1; ++row) {
        std::string line = "#" + std::string(kColumns - 2, '.') + "#";
        const bool is_door_row = row >= door_first_row && row < door_first_row + door_rows;
        if (!is_door_row) line[kMiddleWallColumn] = '#';
        if (row == kPoseRow) line[kLeftPoseColumn] = line[kRightPoseColumn] = 'P';
        rows.push_back(line);
    }
    rows.push_back(outer_wall);
    return rows;
}

std::vector<std::string> l_shaped_room() {
    const std::string upper_row = "#" + std::string(30, '.') + "#";
    const std::string lower_row = "#" + std::string(60, '.') + "#";

    std::vector<std::string> rows{std::string(32, '#')};
    rows.insert(rows.end(), 29, upper_row);
    rows.push_back("#" + std::string(30, '.') + std::string(31, '#'));
    rows.insert(rows.end(), 30, lower_row);
    rows.back()[15] = 'P';
    rows.push_back(std::string(62, '#'));
    return rows;
}

// folded into [0, 90), as a wall has no front
double wall_angle_degrees(const Wall& wall) {
    const Eigen::Vector2d direction = wall.end - wall.start;
    const double degrees = std::atan2(direction.y(), direction.x()) * 180.0 / kPi;
    return std::fmod(std::fmod(degrees, 90.0) + 90.0, 90.0);
}

}  // namespace

TEST_CASE("a run finds the room, its walls and the desk in it, and reports each step") {
    const test::FloorDrawing drawing = test::read_floor_drawing(kRoomWithDesk);

    const ModelResult result =
        test::first_run(snapshot_of(drawing.points), drawing.poses, test::shipped_settings());

    REQUIRE(result.building.levels.size() == 1);
    const Level& level = result.building.levels[0];
    CHECK(result.building.run_id == 7);
    CHECK(result.building.seq == 3);
    CHECK(level.id == "level-1");
    CHECK(level.wall_height == doctest::Approx(test::shipped_settings().wall_height));
    CHECK(level.walls.size() == 4);
    REQUIRE(level.rooms.size() == 1);
    CHECK(level.rooms[0].closed());
    REQUIRE(level.objects.size() == 1);
    CHECK(level.objects[0].room_id == level.rooms[0].id);

    const ModelReport& report = result.report;
    CHECK(report.points_in == drawing.points.size());
    CHECK(report.after_outliers == result.cleaned.size());
    CHECK(report.poses == drawing.poses.size());
    CHECK(report.walls == level.walls.size());
    CHECK(report.rooms == level.rooms.size());
    CHECK(report.objects == level.objects.size());
    CHECK(report.free_space_rooms == 1);
    CHECK(report.outline_sides == 4);
    CHECK(report.duration_ms >= 0.0);
}

TEST_CASE("a narrow corridor gets its four walls and is a closed room") {
    const test::FloorDrawing drawing = test::read_floor_drawing(kNarrowCorridor);

    const ModelResult result =
        test::first_run(snapshot_of(drawing.points), drawing.poses, test::shipped_settings());

    REQUIRE(result.building.levels.size() == 1);
    const Level& level = result.building.levels[0];
    CHECK(level.walls.size() == 4);
    REQUIRE(level.rooms.size() == 1);
    CHECK(level.rooms[0].closed());
}

TEST_CASE("two corridors on either side of a room stay apart from it") {
    const test::FloorDrawing drawing = test::read_floor_drawing(kCorridorRoomCorridor);

    const ModelResult result =
        test::first_run(snapshot_of(drawing.points), drawing.poses, test::shipped_settings());

    REQUIRE(result.building.levels.size() == 1);
    const std::vector<Room>& rooms = result.building.levels[0].rooms;
    REQUIRE(rooms.size() == 3);
    for (const Room& room : rooms) CHECK(room.closed());
    // 3 per corridor; the room's west and east walls each in two pieces, so the ways in stay open
    CHECK(result.building.levels[0].walls.size() == 12);
    // no wall may cut through the room
    CHECK(std::count_if(rooms.begin(), rooms.end(), is_three_by_three) == 1);
}

TEST_CASE("one corridor on the side of a room stays apart from it") {
    const test::FloorDrawing drawing = test::read_floor_drawing(kCorridorRoom);

    const ModelResult result =
        test::first_run(snapshot_of(drawing.points), drawing.poses, test::shipped_settings());

    REQUIRE(result.building.levels.size() == 1);
    const std::vector<Room>& rooms = result.building.levels[0].rooms;
    REQUIRE(rooms.size() == 2);
    for (const Room& room : rooms) CHECK(room.closed());
    // no wall may cut through the room
    CHECK(std::count_if(rooms.begin(), rooms.end(), is_three_by_three) == 1);
    // 3 for the corridor; the room's west wall in two pieces, so the way in stays open
    CHECK(result.building.levels[0].walls.size() == 8);
}

TEST_CASE("two corridors joined by a door are one room") {
    const test::FloorDrawing drawing = test::read_floor_drawing(kCorridorDoorCorridor);

    const ModelResult result =
        test::first_run(snapshot_of(drawing.points), drawing.poses, test::shipped_settings());

    REQUIRE(result.building.levels.size() == 1);
    const std::vector<Room>& rooms = result.building.levels[0].rooms;
    REQUIRE(rooms.size() == 1);
    CHECK(rooms[0].closed());
}

TEST_CASE("an l-shaped room keeps its 6 corners and lists its 6 walls") {
    const test::FloorDrawing drawing = test::read_floor_drawing(l_shaped_room());

    const ModelResult result =
        test::first_run(snapshot_of(drawing.points), drawing.poses, test::shipped_settings());

    REQUIRE(result.building.levels.size() == 1);
    const std::vector<Room>& rooms = result.building.levels[0].rooms;
    REQUIRE(rooms.size() == 1);
    CHECK(rooms[0].closed());
    CHECK(rooms[0].outline.size() == 6);
    CHECK(rooms[0].wall_ids.size() == 6);
}

TEST_CASE("two rooms with a 1.1 m door give 2 rooms, 5 walls and no objects") {
    ModelSettings settings = test::shipped_settings();
    settings.walls.door_max = 1.2;
    const test::FloorDrawing drawing = test::read_floor_drawing(two_rooms_with_door(11));

    const ModelResult result =
        test::first_run(snapshot_of(drawing.points), drawing.poses, settings);

    const Level& level = result.building.levels.at(0);
    CHECK(level.rooms.size() == 2);
    CHECK(level.walls.size() == 5);
    CHECK(level.objects.empty());
}

TEST_CASE("a door exactly walls.door_max wide still splits the rooms") {
    ModelSettings settings = test::shipped_settings();
    settings.walls.door_max = 1.2;
    const test::FloorDrawing drawing = test::read_floor_drawing(two_rooms_with_door(12));

    const ModelResult result =
        test::first_run(snapshot_of(drawing.points), drawing.poses, settings);

    const Level& level = result.building.levels.at(0);
    CHECK(level.rooms.size() == 2);
    CHECK(level.walls.size() == 5);
    CHECK(level.objects.empty());
}

TEST_CASE("a turned map gives its building back turned the same way") {
    const test::FloorDrawing drawing = test::read_floor_drawing(kRoomWithDesk);
    const Eigen::Rotation2Dd turn(30.0 * kPi / 180.0);
    std::vector<LidarPoint> points = drawing.points;
    for (LidarPoint& point : points) {
        point.position.head<2>() = (turn * point.position.head<2>().cast<double>()).cast<float>();
    }
    Trajectory poses = drawing.poses;
    for (Pose& pose : poses) pose.position.head<2>() = turn * pose.position.head<2>();

    const ModelResult result =
        test::first_run(snapshot_of(points), poses, test::shipped_settings());

    CHECK(std::abs(result.report.yaw_deg - 30.0) <= 0.5);
    const Level& level = result.building.levels.at(0);
    REQUIRE(level.walls.size() == 4);
    for (const Wall& wall : level.walls) CHECK(std::abs(wall_angle_degrees(wall) - 30.0) <= 0.5);
    REQUIRE(level.objects.size() == 1);
    CHECK(std::abs(level.objects[0].yaw - result.report.yaw_deg * kPi / 180.0) <= 1e-9);
}

TEST_CASE("a turned room without its right wall has a gap along that side") {
    std::vector<std::string> rows = kRoomWithDesk;
    for (std::size_t row = 1; row + 1 < rows.size(); ++row) rows[row].back() = '.';
    const test::FloorDrawing drawing = test::read_floor_drawing(rows);
    const Eigen::Rotation2Dd turn(30.0 * kPi / 180.0);
    std::vector<LidarPoint> points = drawing.points;
    for (LidarPoint& point : points) {
        point.position.head<2>() = (turn * point.position.head<2>().cast<double>()).cast<float>();
    }
    Trajectory poses = drawing.poses;
    for (Pose& pose : poses) pose.position.head<2>() = turn * pose.position.head<2>();

    const ModelResult result =
        test::first_run(snapshot_of(points), poses, test::shipped_settings());

    const Level& level = result.building.levels.at(0);
    REQUIRE(level.rooms.size() == 1);
    const Room& room = level.rooms[0];
    REQUIRE(room.gaps.size() == 1);
    // the outline starts at the lower-left corner, so its second side is the right one
    CHECK((room.gaps[0].first - room.outline[1]).norm() < 1e-9);
    CHECK((room.gaps[0].second - room.outline[2]).norm() < 1e-9);
}

TEST_CASE(
    "on a tilted floor far from the origin, heights are read from the floor under each thing") {
    // the room 50 m east of the origin, on a floor rising 1 cm per metre eastwards
    const test::FloorDrawing drawing = test::read_floor_drawing(kRoomWithDesk);
    const Plane tilted{0.01, 0.0, 0.0};
    std::vector<LidarPoint> points = drawing.points;
    for (LidarPoint& point : points) {
        point.position.x() += 50.0F;
        point.position.z() += static_cast<float>(tilted.a * point.position.x());
    }
    Trajectory poses = drawing.poses;
    for (Pose& pose : poses) pose.position.x() += 50.0;

    const ModelResult result =
        test::first_run(snapshot_of(points), poses, test::shipped_settings());

    CHECK(result.report.floor_tilt_deg ==
          doctest::Approx(std::atan(0.01) * 180.0 / kPi).epsilon(0.05));
    const Level& level = result.building.levels.at(0);
    // the room middle lies near x = 51.5 m, so about 0.515 m up; c alone would say 0
    CHECK(std::abs(level.floor_z - 0.515) <= 0.02);
    // the desk top is 0.75 m above the floor under it, about 1.26 m up in the map
    REQUIRE(level.objects.size() == 1);
    CHECK(std::abs(level.objects[0].bottom_height - 0.75) <= 0.02);
    CHECK(std::abs(level.objects[0].top_height_seen - 0.75) <= 0.02);
}

}  // namespace vcortex
