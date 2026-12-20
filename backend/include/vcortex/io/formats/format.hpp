#pragma once

#include <functional>
#include <string>
#include <vector>

#include "vcortex/model/model.hpp"

namespace vcortex {

/// One output format of the twin: how to name it, send it, and write a model result in it.
struct Format {
    std::string id;         // "twin-json"; in /ws/twin?format=<id> and /api/twin/<id>
    std::string label;      // "Digital twin (JSON)"; shown in the dropdown
    std::string mime;       // "application/json"
    std::string extension;  // ".json"; for the download name
    bool binary;            // true: send as a binary websocket frame
    std::function<std::string(const ModelResult&)> write;  // std::string holds binary bytes too
};

/// Returns every output format, in the order the viewer lists them.
const std::vector<Format>& formats();

}  // namespace vcortex
