#pragma once

#include <filesystem>
#include <string>

#include "vcortex/model/settings.hpp"

namespace vcortex {

struct Config {
    ModelSettings model;
    double model_period_s = 0.0;  // model worker wake-up, not a model setting
};

/// Load the configuration from the given JSON file, comments allowed. Throws if it cannot be read,
/// or if a setting is missing, unknown or out of its range.
Config load_config(const std::filesystem::path& file);

/// Return the current settings with the wall height from a JSON body such as {"wall_height": 2.7},
/// marked as the user's. Throws std::invalid_argument on any other body or on a height out of
/// range.
ModelSettings set_wall_height(const ModelSettings& current, const std::string& body);

}  // namespace vcortex
