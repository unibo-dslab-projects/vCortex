#pragma once

#include "vcortex/io/files/config.hpp"

namespace vcortex::test {

/// The settings in config/model.jsonc, so the tests check the values the program runs with.
inline const ModelSettings& shipped_settings() {
    static const ModelSettings settings = load_config(VCORTEX_MODEL_CONFIG_FILE).model;
    return settings;
}

}  // namespace vcortex::test
