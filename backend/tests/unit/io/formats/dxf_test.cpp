#include <doctest/doctest.h>

#include <cstddef>
#include <string>

#include "vcortex/io/formats/dxf.hpp"

namespace vcortex {
namespace {

std::size_t count_of(const std::string& text, const std::string& part) {
    std::size_t count = 0;
    for (std::size_t at = text.find(part); at != std::string::npos; at = text.find(part, at + 1)) {
        ++count;
    }
    return count;
}

}  // namespace

TEST_CASE("one wall gives four lines: both faces and both ends") {
    ModelResult result;
    Level level;
    level.walls.push_back({"wall-1", {0.0, 0.0}, {4.0, 0.0}, 0.2, 10});
    result.building.levels.push_back(level);

    CHECK(count_of(to_dxf(result), "\n0\nLINE\n") == 4);
}

TEST_CASE("the name of an l-shaped room sits inside it, not on its inner corner") {
    ModelResult result;
    Level level;
    Room room;
    room.id = "room-1";
    room.outline = {{0.0, 0.0}, {6.0, 0.0}, {6.0, 3.0}, {3.0, 3.0}, {3.0, 6.0}, {0.0, 6.0}};
    level.rooms.push_back(room);
    result.building.levels.push_back(level);

    // three 3 x 3 m squares with middles (1.5, 1.5), (4.5, 1.5) and (1.5, 4.5): mean (2.5, 2.5)
    CHECK(count_of(to_dxf(result), "\n11\n2.500\n21\n2.500\n") == 1);
}

TEST_CASE("a line break in a room name does not break the file") {
    ModelResult result;
    Level level;
    Room room;
    room.id = "room-1";
    room.name = "Kitchen\n0\nEOF";
    room.outline = {{0.0, 0.0}, {4.0, 0.0}, {4.0, 3.0}};
    level.rooms.push_back(room);
    result.building.levels.push_back(level);

    const std::string dxf = to_dxf(result);

    CHECK(count_of(dxf, "\n1\nKitchen 0 EOF\n") == 1);
    CHECK(count_of(dxf, "\n0\nEOF\n") == 1);
}

}  // namespace vcortex
