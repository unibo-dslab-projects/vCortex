#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

#include <Eigen/Core>

#include "vcortex/entities/snapshot.hpp"

namespace vcortex {

struct StoreStatus {
    std::optional<std::uint32_t> run_id;  // empty until the first map
    std::uint32_t seq = 0;
    std::size_t points = 0;
};

// one mutex for everything: take() copies out, so the model runs unlocked and ingest never waits
class MapStore {
public:
    void reset(double voxel_size);

    /// A new run_id drops the old points and poses; the same one replaces each point in its voxel.
    void put_map(std::uint32_t run_id, std::uint32_t seq, const std::vector<LidarPoint>& points);

    /// Returns where each point landed in the point list. Returns nothing, and stores nothing, if
    /// seq does not follow the last one of this run.
    std::optional<std::vector<std::uint32_t>> put_delta(std::uint32_t run_id, std::uint32_t seq,
                                                        const std::vector<LidarPoint>& points);

    /// Drops the poses if they belong to another run.
    void put_poses(std::uint32_t run_id, const std::vector<Pose>& poses);

    /// Returns nothing if the map did not change since the last take.
    std::optional<Survey> take();

    /// Unlike take, leaves the map marked as changed: for a viewer that just joined.
    std::optional<Survey> peek() const;

    /// Marks the map as changed, so the model runs again on it, e.g. after new settings.
    void touch();

    StoreStatus status() const;

private:
    struct KeyHash {
        std::size_t operator()(const Eigen::Vector3i& k) const;
    };

    Eigen::Vector3i key_of(const LidarPoint& p) const;
    // returns the index in points_
    std::size_t upsert(const LidarPoint& p);
    // the caller must already hold mutex_
    Survey copy_locked() const;

    mutable std::mutex mutex_;
    double voxel_size_ = 0.05;
    std::optional<std::uint32_t> run_id_;
    std::uint32_t seq_ = 0;
    // points in a vector, not as map values: take() then copies one contiguous block
    std::vector<LidarPoint> points_;
    std::unordered_map<Eigen::Vector3i, std::size_t, KeyHash> index_;
    Trajectory trajectory_;
    bool dirty_ = false;
};

}  // namespace vcortex
