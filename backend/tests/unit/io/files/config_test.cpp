#include <doctest/doctest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include <nlohmann/json.hpp>

#include "shipped_settings.hpp"
#include "vcortex/io/files/config.hpp"

namespace vcortex {
namespace {

using Json = nlohmann::json;

/// The shipped file, to change one thing in it.
Json shipped_file() {
    std::ifstream input(VCORTEX_MODEL_CONFIG_FILE);
    return Json::parse(input, nullptr, true, true);
}

/// Loads a file with the given text and returns the error, without the name of the file.
std::string error_of(const std::string& text) {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "vcortex_config_test.jsonc";
    std::ofstream(path) << text;
    std::string error;
    try {
        load_config(path);
    } catch (const std::invalid_argument& e) {
        error = e.what();
    }
    std::filesystem::remove(path);
    const std::string prefix = "load_config: " + path.string() + ": ";
    return error.rfind(prefix, 0) == 0 ? error.substr(prefix.size()) : error;
}

}  // namespace

TEST_CASE("the shipped model.jsonc loads, comments included") {
    const Config config = load_config(VCORTEX_MODEL_CONFIG_FILE);
    const Json file = shipped_file();

    CHECK(config.model_period_s == file["model_period_s"].get<double>());
    CHECK(config.model.outlier_mean_k == file["outliers"]["mean_k"].get<int>());
    CHECK(config.model.candidates.min_column == file["candidates"]["min_column"].get<int>());
    CHECK(config.model.walls.door_max == file["walls"]["door_max"].get<double>());
    CHECK(config.model.wall_height_source == HeightSource::Default);
}

TEST_CASE("a file with a missing setting is refused") {
    Json file = shipped_file();
    file["walls"].erase("door_max");
    CHECK(error_of(file.dump()) == "walls.door_max is missing");

    file = shipped_file();
    file.erase("model_period_s");
    CHECK(error_of(file.dump()) == "model_period_s is missing");

    CHECK(error_of("[]") == "model_period_s is missing");
}

TEST_CASE("a file with an unknown key is refused, and the message names its full path") {
    Json file = shipped_file();
    file["walls"]["colour"] = 1;
    CHECK(error_of(file.dump()) == "walls.colour is not a setting");

    file = shipped_file();
    file["colour"] = 1;
    CHECK(error_of(file.dump()) == "colour is not a setting");
}

TEST_CASE("a file with a value of the wrong type is refused") {
    Json file = shipped_file();
    file["walls"]["door_max"] = "wide";
    CHECK(error_of(file.dump()) == "walls.door_max must be a number");

    file = shipped_file();
    file["outliers"]["mean_k"] = 1.5;
    CHECK(error_of(file.dump()) == "outliers.mean_k must be an integer");

    file["outliers"]["mean_k"] = 9999999999;
    CHECK(error_of(file.dump()) == "outliers.mean_k must be an integer in range");

    CHECK(error_of("{").rfind("not valid json: ", 0) == 0);
}

TEST_CASE("a file with a value outside its limits is refused") {
    Json file = shipped_file();
    file["walls"]["door_max"] = 0.1;  // narrower than min_gap: it would never stay open
    CHECK(error_of(file.dump()) == "walls.door_max must be in [0.3, 1.9] (got 0.1)");

    file = shipped_file();
    file["model_period_s"] = 0;
    CHECK(error_of(file.dump()) == "model_period_s must be > 0");
}

TEST_CASE("a file that cannot be read is refused") {
    CHECK_THROWS_AS(load_config("/no/such/model.jsonc"), std::runtime_error);
}

TEST_CASE("a wall height sent by the user is marked as the user's, and nothing else changes") {
    const ModelSettings& current = test::shipped_settings();

    const ModelSettings next = set_wall_height(current, R"({"wall_height": 3.0})");

    CHECK(next.wall_height == doctest::Approx(3.0));
    CHECK(next.wall_height_source == HeightSource::User);
    CHECK(next.walls.door_max == current.walls.door_max);
}

TEST_CASE("a body that is not one good wall height is refused") {
    const ModelSettings& current = test::shipped_settings();
    const char* const only_wall_height = R"(send only wall_height, such as {"wall_height": 2.7})";

    for (const char* body : {R"({"walls": {"door_max": 0.9}})",
                             R"({"wall_height": 3.0, "walls": {"door_max": 0.9}})", "{}", "[]"}) {
        CAPTURE(body);
        CHECK_THROWS_WITH_AS(set_wall_height(current, body), only_wall_height,
                             std::invalid_argument);
    }
    CHECK_THROWS_WITH_AS(set_wall_height(current, R"({"wall_height": "tall"})"),
                         "wall_height must be a number", std::invalid_argument);
    CHECK_THROWS_WITH_AS(set_wall_height(current, R"({"wall_height": 9})"),
                         "wall_height must be in [1.5, 6] (got 9)", std::invalid_argument);
    CHECK_THROWS_AS(set_wall_height(current, "{"), std::invalid_argument);
}

}  // namespace vcortex
