#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <nlohmann/json.hpp>

#include "floor_drawing.hpp"
#include "shipped_settings.hpp"
#include "vcortex/io/formats/json.hpp"
#include "vcortex/model/model.hpp"

namespace vcortex {
namespace {

using Json = nlohmann::ordered_json;

// to_json rounds to millimetres, and another compiler can round the other way
constexpr double kToleranceMetres = 0.001 + 1e-9;
constexpr double kRadiansPerDegree = 3.14159265358979323846 / 180.0;
const std::string kTurnPrefix = "turn_degrees: ";

/// A drawn floor, turned about the map origin before the model sees it.
struct Scene {
    double turn_radians = 0.0;
    std::vector<std::string> rows;
};

/// Reads a scene file: an optional first line `turn_degrees: N`, then the drawing.
Scene read_scene(const std::filesystem::path& path) {
    std::ifstream input(path);
    Scene scene;
    std::string line;
    while (std::getline(input, line)) {
        if (line.rfind(kTurnPrefix, 0) == 0) {
            scene.turn_radians = std::stod(line.substr(kTurnPrefix.size())) * kRadiansPerDegree;
            continue;
        }

        scene.rows.push_back(line);
    }

    return scene;
}

/// Runs the model on the scene and returns its twin, without the run time that changes each run.
Json twin_of(const Scene& scene) {
    const test::FloorDrawing drawing = test::read_floor_drawing(scene.rows);
    const Eigen::Rotation2Dd turn(scene.turn_radians);
    Snapshot snapshot;
    for (LidarPoint point : drawing.points) {
        point.position.head<2>() = (turn * point.position.head<2>().cast<double>()).cast<float>();
        snapshot.points.push_back(point);
    }

    Trajectory poses = drawing.poses;
    for (Pose& pose : poses) {
        pose.position.head<2>() = turn * pose.position.head<2>();
        pose.yaw += scene.turn_radians;
    }

    Json twin = Json::parse(to_json(run_model(snapshot, poses, test::shipped_settings())));
    twin["report"]["duration_ms"] = 0;  // run time changes every run
    return twin;
}

/// Appends one line per field that differs, named by its path, such as `levels[0].walls[2].end[0]`.
void collect_differences(const Json& expected, const Json& actual, const std::string& path,
                         std::vector<std::string>& differences) {
    const std::string mismatch = path + ": expected " + expected.dump() + ", got " + actual.dump();
    if (expected.is_number() && actual.is_number()) {
        if (std::abs(expected.get<double>() - actual.get<double>()) > kToleranceMetres) {
            differences.push_back(mismatch);
        }
        return;
    }

    if (expected.type() != actual.type() || expected.size() != actual.size()) {
        differences.push_back(path + ": expected " + std::to_string(expected.size()) +
                              " items of type " + expected.type_name() + ", got " +
                              std::to_string(actual.size()) + " of type " + actual.type_name());
        return;
    }

    if (expected.is_object()) {
        for (const auto& [key, value] : expected.items()) {
            if (!actual.contains(key)) {
                differences.push_back(path + "." + key + ": missing");
                continue;
            }

            collect_differences(value, actual.at(key), path + "." + key, differences);
        }
        return;
    }

    if (expected.is_array()) {
        for (std::size_t i = 0; i < expected.size(); ++i) {
            collect_differences(expected[i], actual[i], path + "[" + std::to_string(i) + "]",
                                differences);
        }
        return;
    }

    if (expected != actual) differences.push_back(mismatch);
}

std::vector<std::filesystem::path> scene_files() {
    std::vector<std::filesystem::path> paths;
    for (const auto& entry : std::filesystem::directory_iterator(VCORTEX_SCENES_DIRECTORY)) {
        if (entry.path().extension() == ".txt") paths.push_back(entry.path());
    }

    std::sort(paths.begin(), paths.end());
    return paths;
}

// VCORTEX_UPDATE_EXPECTED=1 makes today's twins the new expected files
bool is_updating_expected() {
    const char* value = std::getenv("VCORTEX_UPDATE_EXPECTED");
    return value != nullptr && std::string(value) == "1";
}

}  // namespace

TEST_CASE("each drawn scene still gives its saved twin") {
    const std::vector<std::filesystem::path> scenes = scene_files();
    REQUIRE_FALSE(scenes.empty());

    for (const std::filesystem::path& scene_path : scenes) {
        INFO("scene: ", scene_path.filename().string());
        const Json twin = twin_of(read_scene(scene_path));
        std::filesystem::path expected_path = scene_path;
        expected_path.replace_extension(".json");
        if (is_updating_expected()) {
            std::ofstream(expected_path) << twin.dump(2) << '\n';
            continue;
        }

        std::ifstream expected_file(expected_path);
        REQUIRE_MESSAGE(expected_file, "no expected twin; run with VCORTEX_UPDATE_EXPECTED=1");
        std::vector<std::string> differences;
        collect_differences(Json::parse(expected_file), twin, "twin", differences);
        std::string report;
        for (const std::string& difference : differences) report += difference + "\n";
        CHECK_MESSAGE(differences.empty(), report);
    }
}

}  // namespace vcortex
