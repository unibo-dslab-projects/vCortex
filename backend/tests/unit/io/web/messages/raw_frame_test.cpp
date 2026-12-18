#include <doctest/doctest.h>

#include <initializer_list>
#include <string>
#include <vector>

#include "vcortex/io/web/messages/raw_frame.hpp"

namespace vcortex {
namespace {

std::string bytes_of(std::initializer_list<int> values) {
    std::string bytes;
    for (int value : values) bytes.push_back(static_cast<char>(value));
    return bytes;
}

}  // namespace

// little-endian float32: 1.0f = 00 00 80 3F, 2.0f = 00 00 00 40
TEST_CASE("a map of 2 points gives the header, then x y z per point") {
    const std::vector<LidarPoint> points = {{{1.0F, 2.0F, 0.0F}}, {{0.0F, 0.0F, 1.0F}}};

    const std::string expected = bytes_of({
        0x01, 0, 0,    0,    7, 0, 0, 0,    3, 0, 0,    0,
        2,    0, 0,    0,                                      // map, run 7, seq 3, 2 points
        0,    0, 0x80, 0x3F, 0, 0, 0, 0x40, 0, 0, 0,    0,     // 1, 2, 0
        0,    0, 0,    0,    0, 0, 0, 0,    0, 0, 0x80, 0x3F,  // 0, 0, 1
    });
    CHECK(encode_raw_map(7, 3, points) == expected);
}

TEST_CASE("a change of 1 point gives the header, then x y z and its index") {
    const std::vector<LidarPoint> points = {{{2.0F, 0.0F, 0.0F}}};

    const std::string expected = bytes_of({
        0x02, 0, 0, 0,    7, 0, 0, 0, 4, 0, 0, 0, 1, 0, 0, 0,  // delta, run 7, seq 4, 1 point
        0,    0, 0, 0x40, 0, 0, 0, 0, 0, 0, 0, 0, 5, 0, 0, 0,  // 2, 0, 0, index 5
    });
    CHECK(encode_raw_delta(7, 4, points, {5}) == expected);
}

}  // namespace vcortex
