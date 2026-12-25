#pragma once

#include <filesystem>
#include <string>

#include "vcortex/model/settings.hpp"

namespace vcortex {

struct Config {
    ModelSettings model;
    double model_period_s = 0.0;  // not a model setting
};

/// Comments are allowed. Throws if the file cannot be read, or if a setting is missing, unknown or
/// out of its range.
Config load_config(const std::filesystem::path& file);

/// body is such as {"wall_height": 2.7}; the height is marked as the user's. Throws
/// std::invalid_argument on any other body or on a height out of range.
ModelSettings set_wall_height(const ModelSettings& current, const std::string& body);

}  // namespace vcortex
