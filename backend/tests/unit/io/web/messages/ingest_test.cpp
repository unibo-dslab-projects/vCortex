#include <doctest/doctest.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "vcortex/io/web/messages/ingest.hpp"

namespace vcortex {
namespace {

std::string one_pose_frame(float x, float yaw) {
    std::string bytes(kFrameHeaderSize + kPoseRecordSize, '\0');
    bytes[0] = static_cast<char>(FrameKind::Poses);
    const std::uint32_t count = 1;
    std::memcpy(&bytes[12], &count, sizeof count);
    const float position_and_yaw[4] = {x, 2.0F, 0.0F, yaw};
    std::memcpy(&bytes[kFrameHeaderSize + 8], position_and_yaw, sizeof position_and_yaw);
    return bytes;
}

}  // namespace

TEST_CASE("a pose frame gives its pose") {
    const IngestFrame frame = decode_frame(one_pose_frame(1.5F, 0.25F));

    REQUIRE(frame.poses.size() == 1);
    CHECK(frame.poses[0].position.x() == 1.5);
    CHECK(frame.poses[0].yaw == 0.25);
}

TEST_CASE("a pose that is not finite is refused") {
    const float not_a_number = std::numeric_limits<float>::quiet_NaN();
    const float infinity = std::numeric_limits<float>::infinity();

    CHECK_THROWS_AS(decode_frame(one_pose_frame(not_a_number, 0.0F)), std::invalid_argument);
    CHECK_THROWS_AS(decode_frame(one_pose_frame(1.5F, infinity)), std::invalid_argument);
}

TEST_CASE("a voxel size is accepted only from 0.1 mm to 1 m") {
    CHECK(is_valid_voxel_size(0.05));
    CHECK(is_valid_voxel_size(kMinVoxelSizeMetres));
    CHECK(is_valid_voxel_size(kMaxVoxelSizeMetres));
    CHECK_FALSE(is_valid_voxel_size(1e-9));
    CHECK_FALSE(is_valid_voxel_size(1.5));
    CHECK_FALSE(is_valid_voxel_size(0.0));
    CHECK_FALSE(is_valid_voxel_size(std::numeric_limits<double>::quiet_NaN()));
}

TEST_CASE("a hello gives the source's name, token and voxel size") {
    const Hello hello = decode_hello(
        R"({"type":"hello","protocol":2,"source":"go2","token":"abc","voxel_size":0.05})");

    CHECK(hello.source == "go2");
    CHECK(hello.token == "abc");
    CHECK(hello.voxel_size == doctest::Approx(0.05));
}

TEST_CASE("a message that is not a hello of this protocol is refused") {
    CHECK_THROWS_WITH(decode_hello(R"({"type":"map","protocol":2})"), "hello first");
    CHECK_THROWS_WITH(decode_hello(R"({"type":"hello","protocol":1})"), "unsupported protocol");
    CHECK_THROWS(decode_hello("not json"));
}

TEST_CASE("a hello with a bad voxel size is refused") {
    CHECK_THROWS_WITH(decode_hello(R"({"type":"hello","protocol":2,"voxel_size":2.0})"),
                      "bad voxel_size");
}

TEST_CASE("the rooms message gives each room its outline and its gaps") {
    Room open_room;
    open_room.id = "room-1";
    open_room.outline = {{0.0, 0.0}, {4.0, 0.0}, {4.0, 3.0}, {0.0, 3.0}};
    open_room.gaps = {{{4.0, 0.5}, {4.0, 3.0}}};
    Room closed_room;
    closed_room.id = "room-2";
    closed_room.outline = {{4.5, 0.0}, {7.0, 0.0}, {7.0, 3.0}, {4.5, 3.0}};
    Level level;
    level.rooms = {open_room, closed_room};
    const Building building{7, 412, {level}};

    CHECK(nlohmann::json::parse(encode_rooms(building)) == nlohmann::json::parse(R"({
        "type": "rooms", "run_id": 7, "seq": 412, "rooms": [
            {"id": "room-1", "outline": [[0.0, 0.0], [4.0, 0.0], [4.0, 3.0], [0.0, 3.0]],
             "gaps": [[[4.0, 0.5], [4.0, 3.0]]]},
            {"id": "room-2", "outline": [[4.5, 0.0], [7.0, 0.0], [7.0, 3.0], [4.5, 3.0]],
             "gaps": []}]})"));
}

TEST_CASE("a token needs 32 or more letters and digits") {
    const std::string thirty_two_characters = "3f9c2a7e5b1d48e6a0c4f7b2d9e1a835";

    CHECK(is_valid_token(thirty_two_characters));
    CHECK_FALSE(is_valid_token(thirty_two_characters.substr(1)));
    CHECK_FALSE(is_valid_token(""));
    CHECK_FALSE(is_valid_token(thirty_two_characters + "\""));
}
}  // namespace vcortex
