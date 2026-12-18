#include <doctest/doctest.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>

#include "vcortex/io/web/messages/ingest.hpp"

namespace vcortex {
namespace {

// one pose at (x, 2, 0) facing yaw, laid out as the robot sends it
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

TEST_CASE("a frame id is refused when empty or holding a control character") {
    CHECK(is_valid_frame_id("camera_init"));
    CHECK(is_valid_frame_id("caméra"));
    CHECK_FALSE(is_valid_frame_id(""));
    CHECK_FALSE(is_valid_frame_id("map\nend_header"));
    CHECK_FALSE(is_valid_frame_id("map\x7F"));
}

TEST_CASE("a hello gives the source's name, token, frame and voxel size") {
    const Hello hello = decode_hello(
        R"({"type":"hello","protocol":2,"source":"go2","token":"abc","frame_id":"camera_init",)"
        R"("voxel_size":0.05})");

    CHECK(hello.source == "go2");
    CHECK(hello.token == "abc");
    CHECK(hello.frame_id == "camera_init");
    CHECK(hello.voxel_size == doctest::Approx(0.05));
}

TEST_CASE("a message that is not a hello of this protocol is refused") {
    CHECK_THROWS_WITH(decode_hello(R"({"type":"map","protocol":2})"), "hello first");
    CHECK_THROWS_WITH(decode_hello(R"({"type":"hello","protocol":1})"), "unsupported protocol");
    CHECK_THROWS(decode_hello("not json"));
}

TEST_CASE("a hello with a bad frame id or voxel size is refused") {
    CHECK_THROWS_WITH(
        decode_hello(R"({"type":"hello","protocol":2,"frame_id":"","voxel_size":0.05})"),
        "bad frame_id");
    CHECK_THROWS_WITH(
        decode_hello(R"({"type":"hello","protocol":2,"frame_id":"map","voxel_size":2.0})"),
        "bad voxel_size");
}

TEST_CASE("a token needs 32 or more letters and digits") {
    const std::string thirty_two_characters = "3f9c2a7e5b1d48e6a0c4f7b2d9e1a835";

    CHECK(is_valid_token(thirty_two_characters));
    CHECK_FALSE(is_valid_token(thirty_two_characters.substr(1)));
    CHECK_FALSE(is_valid_token(""));
    CHECK_FALSE(is_valid_token(thirty_two_characters + "\""));
}
}  // namespace vcortex
