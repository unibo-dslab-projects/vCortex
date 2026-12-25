#pragma once

#include <cstddef>

#include <nlohmann/json.hpp>

#include "vcortex/app/state.hpp"
#include "vcortex/app/store.hpp"
#include "vcortex/model/model.hpp"
#include "vcortex/model/settings.hpp"

namespace vcortex {

// json bodies of the http answers; backend/schema/<name>.schema.json describes each one

/// GET /api/formats
nlohmann::ordered_json formats_json();

/// GET and PUT /api/settings; holds the limits of the height, so the page needs no copy of them.
nlohmann::ordered_json settings_json(const ModelSettings& settings);

/// GET /api/status; report is null before the first run.
nlohmann::ordered_json status_json(const SourceStatus& source, const StoreStatus& store,
                                   const ModelReport* report, std::size_t raw_clients,
                                   std::size_t twin_clients);

}  // namespace vcortex
