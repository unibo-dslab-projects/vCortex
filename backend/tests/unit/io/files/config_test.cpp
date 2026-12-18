#include <doctest/doctest.h>

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include "vcortex/io/files/config.hpp"

namespace vcortex {
namespace {

const ModelSettings kDefaults{};

/// Writes text to a file in the temporary directory and returns its path.
std::filesystem::path write_config(const std::string& text) {
    const std::filesystem::path path =
        std::filesystem::temp_directory_path() / "vcortex_config_test.json";
    std::ofstream(path) << text;
    return path;
}

}  // namespace

TEST_CASE("a setting sent changes only that setting") {
    const ModelSettings next = apply_settings(kDefaults, R"({"walls": {"door_max": 0.9}})");

    CHECK(next.walls.door_max == doctest::Approx(0.9));
    CHECK(next.walls.thickness == doctest::Approx(kDefaults.walls.thickness));
    CHECK(next.wall_height_source == HeightSource::Default);
}

TEST_CASE("a wall height sent by the user is marked as the user's") {
    const ModelSettings next = apply_settings(kDefaults, R"({"wall_height": 3.0})");

    CHECK(next.wall_height == doctest::Approx(3.0));
    CHECK(next.wall_height_source == HeightSource::User);
}

TEST_CASE("an unknown key is refused, and the message names its full path") {
    CHECK_THROWS_WITH_AS(apply_settings(kDefaults, R"({"colour": 1})"), "colour is not a setting",
                         std::invalid_argument);
    CHECK_THROWS_WITH_AS(apply_settings(kDefaults, R"({"walls": {"colour": 1}})"),
                         "walls.colour is not a setting", std::invalid_argument);
}

TEST_CASE("a body of the wrong shape is refused") {
    CHECK_THROWS_WITH_AS(apply_settings(kDefaults, R"({"walls": {"door_max": "wide"}})"),
                         "walls.door_max must be a number", std::invalid_argument);
    CHECK_THROWS_WITH_AS(apply_settings(kDefaults, R"({"outliers": {"mean_k": 1.5}})"),
                         "outliers.mean_k must be an integer", std::invalid_argument);
    CHECK_THROWS_WITH_AS(apply_settings(kDefaults, R"({"outliers": {"mean_k": 9999999999}})"),
                         "outliers.mean_k must be an integer in range", std::invalid_argument);
    CHECK_THROWS_WITH_AS(apply_settings(kDefaults, "[]"), "settings must be an object",
                         std::invalid_argument);
    CHECK_THROWS_WITH_AS(apply_settings(kDefaults, R"({"walls": 1})"), "walls must be an object",
                         std::invalid_argument);
    CHECK_THROWS_AS(apply_settings(kDefaults, "{"), std::invalid_argument);
}

TEST_CASE("a value outside its limits is refused") {
    // a door narrower than min_gap would never stay open
    CHECK_THROWS_AS(apply_settings(kDefaults, R"({"walls": {"door_max": 0.1}})"),
                    std::invalid_argument);
}

TEST_CASE("the shipped model.json loads") {
    const Config config = load_config(VCORTEX_MODEL_CONFIG_FILE);

    CHECK(config.model_period_s == doctest::Approx(3.0));
    CHECK(config.model.outline.min_intensity == doctest::Approx(90.0));
}

TEST_CASE("a config file that cannot be read or holds a bad period is refused") {
    CHECK_THROWS_AS(load_config("/no/such/model.json"), std::runtime_error);

    const std::filesystem::path path = write_config(R"({"model_period_s": 0})");
    CHECK_THROWS_WITH_AS(load_config(path),
                         ("load_config: " + path.string() + ": model_period_s must be > 0").c_str(),
                         std::invalid_argument);
    std::filesystem::remove(path);
}

}  // namespace vcortex
