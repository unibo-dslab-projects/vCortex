#include <doctest/doctest.h>

#include <fstream>
#include <string>

#include <nlohmann/json.hpp>

#include "vcortex/io/web/answers.hpp"

namespace {

using Json = nlohmann::ordered_json;

// the frontend tests check these files against backend/schema, so they must stay the real answers
Json saved_answer(const std::string& file_name) {
    std::ifstream saved_file(std::string(VCORTEX_ANSWERS_DIRECTORY) + "/" + file_name);
    REQUIRE_MESSAGE(saved_file, "no saved answer ", file_name);
    return Json::parse(saved_file);
}

}  // namespace

namespace vcortex {

TEST_CASE("the formats answer lists every format in the viewer's order") {
    CHECK(formats_json() == saved_answer("formats.json"));
}

TEST_CASE("the settings answer gives the wall height, who set it and its limits") {
    ModelSettings settings;
    settings.wall_height = 3.0;
    settings.wall_height_source = HeightSource::User;

    CHECK(settings_json(settings) == saved_answer("settings.json"));
}

TEST_CASE("the status answer after a model run carries its report") {
    const SourceStatus source{false, "robot", true};
    const StoreStatus store{7, 3, 1200};
    ModelReport report;
    report.points_in = 1200;
    report.after_outliers = 1150;
    report.floor_tilt_deg = 0.5;
    report.free_space_area = 16.0;
    report.free_space_rooms = 1;
    report.outline_sides = 4;
    report.yaw_deg = 1.25;
    report.poses = 40;
    report.walls = 4;
    report.rooms = 1;
    report.objects = 2;
    report.duration_ms = 12.5;

    CHECK(status_json(source, store, &report, 2, 1) == saved_answer("status.json"));
}

TEST_CASE("the status answer before the first run has no run id and no model") {
    const SourceStatus source{true, "office.pcd", false};

    CHECK(status_json(source, StoreStatus{}, nullptr, 0, 0) ==
          saved_answer("status_before_first_run.json"));
}

}  // namespace vcortex
