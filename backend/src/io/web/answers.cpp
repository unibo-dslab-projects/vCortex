#include "vcortex/io/web/answers.hpp"

#include "vcortex/io/formats/format.hpp"

namespace vcortex {

namespace {

using Json = nlohmann::ordered_json;

Json report_json(const ModelReport& r) {
    return {{"points_in", r.points_in},
            {"after_outliers", r.after_outliers},
            {"floor_tilt_deg", r.floor_tilt_deg},
            {"free_space_area_m2", r.free_space_area},
            {"free_space_rooms", r.free_space_rooms},
            {"outline_sides", r.outline_sides},
            {"yaw_deg", r.yaw_deg},
            {"poses", r.poses},
            {"walls", r.walls},
            {"rooms", r.rooms},
            {"objects", r.objects},
            {"duration_ms", r.duration_ms}};
}

}  // namespace

Json formats_json() {
    Json out = Json::array();
    for (const Format& format : formats()) {
        out.push_back({{"id", format.id}, {"label", format.label}, {"binary", format.binary}});
    }
    return out;
}

Json settings_json(const ModelSettings& s) {
    return {{"wall_height", s.wall_height},
            {"wall_height_source", s.wall_height_source == HeightSource::User ? "user" : "default"},
            {"wall_height_min", kWallHeightMin},
            {"wall_height_max", kWallHeightMax}};
}

Json status_json(const SourceStatus& source, const StoreStatus& store, const ModelReport* report,
                 std::size_t raw_clients, std::size_t twin_clients) {
    return {{"mode", source.is_offline ? "offline" : "live"},
            {"source", source.name},
            {"connected", source.is_connected},
            {"run_id", store.run_id ? Json(*store.run_id) : Json(nullptr)},
            {"seq", store.seq},
            {"points", store.points},
            {"model", report ? report_json(*report) : Json(nullptr)},
            {"clients", {{"raw", raw_clients}, {"twin", twin_clients}}}};
}

}  // namespace vcortex
