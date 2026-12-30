#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <variant>
#include <vector>

#include "vcortex/entities/building.hpp"

namespace vcortex {

// what each one means, and its value, is in config/model.jsonc

struct CandidateParams {
    double band_lo = 0.0;
    double band_top_margin = 0.0;
    double cell = 0.0;
    std::uint16_t min_column = 0;
};

struct ObjectParams {
    double cell = 0.0;
    int cell_min_points = 0;
    double close_radius = 0.0;
    double split_radius = 0.0;
    double min_box_side = 0.0;
    int cluster_min_points = 0;
};

struct WallParams {
    double collinear_tolerance = 0.0;
    double min_gap = 0.0;
    double door_max = 0.0;
    double corner_gap = 0.0;
    double thickness = 0.0;
    double object_clearance = 0.0;
};

struct RoomParams {
    double min_area = 0.0;
    double wall_touch_distance = 0.0;
};

struct FreeSpaceParams {
    double floor_band = 0.0;
    double low_lo = 0.0;
    double low_hi = 0.0;
    std::uint16_t min_points = 0;
    double tall_from = 0.0;
};

struct OutlineParams {
    double band_lo = 0.0;
    double strip = 0.0;
    double max_reach = 0.0;
    double max_gap = 0.0;
    double face_depth = 0.0;
    double segment_jump = 0.0;
    int min_strips_per_segment = 0;
    double merge_distance = 0.0;
    double dent_depth = 0.0;
    double dent_length = 0.0;
    double corner_max_extension = 0.0;
    double corner_overshoot = 0.0;
    double min_intensity = 0.0;
};

/// The values of the model. All zero, which is not valid, until load_config fills them.
struct ModelSettings {
    double wall_height = 0.0;
    HeightSource wall_height_source = HeightSource::Default;
    int outlier_mean_k = 0;
    double outlier_stddev_mul = 0.0;
    CandidateParams candidates;
    ObjectParams objects;
    WallParams walls;
    RoomParams rooms;
    FreeSpaceParams free_space;
    OutlineParams outline;
};

/// One setting: its key in the file, the field it fills, and the range of its value, both ends
/// included.
struct Setting {
    using Field = std::variant<double*, int*, std::uint16_t*>;

    const char* key;  // with its group, such as "walls.door_max"
    Field field;
    double minimum, maximum;
};

/// Lists every setting, with fields that point into settings. A range may depend on other values,
/// so it holds only for the values settings has during the call.
std::vector<Setting> list_settings(ModelSettings& settings);

inline constexpr double kWallHeightMin = 1.5;
inline constexpr double kWallHeightMax = 6.0;

/// Returns the first value out of its range, as a message that names its key; nothing if all are
/// good.
std::optional<std::string> validate(ModelSettings settings);

}  // namespace vcortex
