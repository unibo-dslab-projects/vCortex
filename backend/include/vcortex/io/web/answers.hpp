#pragma once

#include <cstddef>

#include <nlohmann/json.hpp>

#include "vcortex/app/state.hpp"
#include "vcortex/app/store.hpp"
#include "vcortex/model/model.hpp"
#include "vcortex/model/settings.hpp"

namespace vcortex {

// json bodies of the http answers; backend/schema/<name>.schema.json describes each one

/// GET /api/formats: id, label and binary flag of every output format, in the viewer's order.
nlohmann::ordered_json formats_json();

/// GET and PUT /api/settings: the wall height in metres, whether the default or the user
/// set it, and the limits it must stay strictly between, so the page needs no copy of them.
nlohmann::ordered_json settings_json(const ModelSettings& settings);

/// GET /api/status: where the map comes from, its run, seq and size, the last model run's
/// report (null when report is null, before the first run) and how many viewers are open.
nlohmann::ordered_json status_json(const SourceStatus& source, const StoreStatus& store,
                                   const ModelReport* report, std::size_t raw_clients,
                                   std::size_t twin_clients);

}  // namespace vcortex
