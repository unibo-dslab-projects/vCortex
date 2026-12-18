#include <doctest/doctest.h>

#include <string>

#include "vcortex/io/formats/ply.hpp"

namespace vcortex {

TEST_CASE("the header counts the points and each point takes 12 little-endian bytes") {
    ModelResult result;
    result.building.frame_id = "map";
    result.cleaned = {{{1.0F, 0.0F, 0.0F}}, {{0.0F, 0.0F, 2.0F}}};

    const std::string ply = to_ply(result);

    const std::string header_end = "end_header\n";
    const std::size_t body_start = ply.find(header_end) + header_end.size();
    CHECK(ply.find("element vertex 2\n") != std::string::npos);
    CHECK(ply.size() - body_start == 2 * 12);
    // 1.0f is 0x3F800000, lowest byte first
    CHECK(ply.substr(body_start, 4) == std::string("\x00\x00\x80\x3F", 4));
}

}  // namespace vcortex
