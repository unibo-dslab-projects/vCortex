#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "vcortex/entities/building.hpp"
#include "vcortex/entities/lidar_point.hpp"
#include "vcortex/entities/snapshot.hpp"

namespace vcortex {

// byte layout in docs/protocol.qd; little-endian, as robot (arm64) and laptop (x86-64) both are, so
// no byte swaps

inline constexpr int kIngestProtocol = 2;
inline constexpr std::size_t kFrameHeaderSize = 16;

// below 0.1 mm a point at a few metres overflows the int voxel key; above 1 m a room is one voxel
inline constexpr double kMinVoxelSizeMetres = 1e-4;
inline constexpr double kMaxVoxelSizeMetres = 1.0;

inline constexpr std::size_t kMinTokenLength = 32;

enum class FrameKind : std::uint8_t {
    Map = 1,
    Delta = 2,
    Poses = 3,
};

struct FrameHeader {
    FrameKind kind;
    std::uint32_t run_id;
    std::uint32_t seq;
    std::uint32_t count;
};

inline constexpr std::size_t kVoxelRecordSize = 20;

// time_ns comes first to stay 8-byte aligned; as a double it would lose about 0.2 us
inline constexpr std::size_t kPoseRecordSize = 24;

// 0 for unknown kind: the decoder refuses the frame, never guesses a size
constexpr std::size_t record_size(FrameKind kind) {
    switch (kind) {
        case FrameKind::Map:
        case FrameKind::Delta:
            return kVoxelRecordSize;
        case FrameKind::Poses:
            return kPoseRecordSize;
    }
    return 0;
}

struct IngestFrame {
    FrameHeader header;
    std::vector<LidarPoint> points;
    std::vector<Pose> poses;
};

/// Both ends count; false for nan.
bool is_valid_voxel_size(double voxel_size_metres);

// kMinTokenLength or more letters and digits: the bridge writes the token into its json hello
// unescaped, so a quote or a backslash would break it
bool is_valid_token(const std::string& token);

struct Hello {
    std::string source;       // a name for people; may be empty
    std::string token;        // may be empty; checking it is up to the caller
    double voxel_size = 0.0;  // metres
};

/// Reads a hello. Throws std::invalid_argument when the message is not a hello of this protocol,
/// or has a bad voxel_size, and a json error when it is not json at all.
Hello decode_hello(const std::string& text);

/// Throws std::invalid_argument on a short frame, an unknown kind, a wrong size, or a point or
/// pose that is not finite.
IngestFrame decode_frame(const std::string& bytes);

/// The rooms message, the only one that tells the source about the model.
std::string encode_rooms(const Building& building);

}  // namespace vcortex
