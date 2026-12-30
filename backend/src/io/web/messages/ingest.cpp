#include "vcortex/io/web/messages/ingest.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

namespace vcortex {

namespace {

// memcpy: bytes from the socket are not aligned
template <typename T>
T read_at(const std::string& bytes, std::size_t offset) {
    T v;
    std::memcpy(&v, bytes.data() + offset, sizeof v);
    return v;
}

}  // namespace

bool is_valid_voxel_size(double voxel_size_metres) {
    return voxel_size_metres >= kMinVoxelSizeMetres && voxel_size_metres <= kMaxVoxelSizeMetres;
}

bool is_valid_token(const std::string& token) {
    const auto is_letter_or_digit = [](unsigned char character) {
        return std::isalnum(character) != 0;
    };
    return token.size() >= kMinTokenLength &&
           std::all_of(token.begin(), token.end(), is_letter_or_digit);
}

Hello decode_hello(const std::string& text) {
    const nlohmann::json message = nlohmann::json::parse(text);
    if (message.at("type") != "hello") throw std::invalid_argument("hello first");
    if (message.at("protocol").get<int>() != kIngestProtocol) {
        throw std::invalid_argument("unsupported protocol");
    }

    Hello hello;
    hello.voxel_size = message.at("voxel_size").get<double>();
    if (!is_valid_voxel_size(hello.voxel_size)) throw std::invalid_argument("bad voxel_size");

    hello.source = message.value("source", "");
    hello.token = message.value("token", "");
    return hello;
}

IngestFrame decode_frame(const std::string& bytes) {
    if (bytes.size() < kFrameHeaderSize) throw std::invalid_argument("frame shorter than a header");

    IngestFrame frame;
    frame.header.kind = static_cast<FrameKind>(read_at<std::uint8_t>(bytes, 0));
    frame.header.run_id = read_at<std::uint32_t>(bytes, 4);
    frame.header.seq = read_at<std::uint32_t>(bytes, 8);
    frame.header.count = read_at<std::uint32_t>(bytes, 12);

    const std::size_t record = record_size(frame.header.kind);
    if (record == 0) throw std::invalid_argument("unknown frame kind");
    // 64-bit on both supported targets, so count * record cannot wrap
    const std::size_t count = frame.header.count;
    if (bytes.size() != kFrameHeaderSize + count * record) {
        throw std::invalid_argument("frame size does not match its count");
    }

    for (std::size_t i = 0; i < count; ++i) {
        const std::size_t at = kFrameHeaderSize + i * record;
        if (frame.header.kind == FrameKind::Poses) {
            Pose p;
            p.time_ns = read_at<std::int64_t>(bytes, at);
            p.position.x() = static_cast<double>(read_at<float>(bytes, at + 8));
            p.position.y() = static_cast<double>(read_at<float>(bytes, at + 12));
            p.position.z() = static_cast<double>(read_at<float>(bytes, at + 16));
            p.yaw = static_cast<double>(read_at<float>(bytes, at + 20));
            // a cell index from nan is undefined behaviour
            if (!p.position.allFinite() || !std::isfinite(p.yaw)) {
                throw std::invalid_argument("frame holds a pose that is not finite");
            }
            frame.poses.push_back(p);
        } else {
            LidarPoint p;
            p.position.x() = read_at<float>(bytes, at);
            p.position.y() = read_at<float>(bytes, at + 4);
            p.position.z() = read_at<float>(bytes, at + 8);
            p.intensity = read_at<float>(bytes, at + 12);
            p.num_scan_seen = read_at<std::uint32_t>(bytes, at + 16);
            // a voxel key from nan is undefined behaviour
            if (!p.position.allFinite()) {
                throw std::invalid_argument("frame holds a point that is not finite");
            }
            frame.points.push_back(p);
        }
    }
    return frame;
}

std::string encode_rooms(const Building& building) {
    using Json = nlohmann::ordered_json;
    const auto xy = [](const Eigen::Vector2d& v) { return Json::array({v.x(), v.y()}); };
    Json rooms = Json::array();
    for (const Level& level : building.levels) {
        for (const Room& room : level.rooms) {
            Json outline = Json::array(), gaps = Json::array();
            for (const Eigen::Vector2d& corner : room.outline) outline.push_back(xy(corner));
            for (const auto& [start, end] : room.gaps) {
                gaps.push_back(Json::array({xy(start), xy(end)}));
            }
            rooms.push_back({{"id", room.id}, {"outline", outline}, {"gaps", gaps}});
        }
    }
    return Json{
        {"type", "rooms"}, {"run_id", building.run_id}, {"seq", building.seq}, {"rooms", rooms}}
        .dump();
}

}  // namespace vcortex
