#include <doctest/doctest.h>

#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "vcortex/io/formats/json.hpp"

namespace vcortex {
namespace {

/// One square room bounded by one wall, with the wall id the room lists.
ModelResult one_room_result(const std::string& listed_wall_id) {
    ModelResult result;
    result.building.frame_id = "map";
    Level level;
    level.id = "level-0";
    level.walls.push_back({"wall-1", {0.0, 0.0}, {4.0004, 0.0}, 0.2, 10});
    Room room;
    room.id = "room-1";
    room.outline = {{0.0, 0.0}, {4.0, 0.0}, {4.0, 3.0}, {0.0, 3.0}};
    room.wall_ids = {listed_wall_id};
    level.rooms.push_back(room);
    result.building.levels.push_back(level);
    return result;
}

}  // namespace

TEST_CASE("a room listing a wall id that points at nothing is refused") {
    CHECK_THROWS_AS(to_json(one_room_result("wall-9")), std::invalid_argument);
}

TEST_CASE("a normal building is written in millimetres") {
    const nlohmann::json twin = nlohmann::json::parse(to_json(one_room_result("wall-1")));

    const nlohmann::json& level = twin["levels"][0];
    CHECK(level["rooms"][0]["wall_ids"][0] == "wall-1");
    CHECK(level["walls"][0]["end"][0] == 4.0);
}

}  // namespace vcortex
