#include "vcortex/io/formats/format.hpp"

#include "vcortex/io/formats/dxf.hpp"
#include "vcortex/io/formats/json.hpp"
#include "vcortex/io/formats/ply.hpp"

namespace vcortex {

const std::vector<Format>& formats() {
    static const std::vector<Format> all = {
        {"twin-json", "Digital twin (JSON)", "application/json", ".json", false, to_json},
        {"dxf", "Floor plan (DXF)", "image/vnd.dxf", ".dxf", false, to_dxf},
        // ply has no registered media type
        {"ply", "Cleaned cloud (PLY)", "application/octet-stream", ".ply", true, to_ply},
    };
    return all;
}

}  // namespace vcortex
