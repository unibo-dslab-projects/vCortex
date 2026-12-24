#include "vcortex/io/files/config.hpp"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <variant>

#include <nlohmann/json.hpp>

namespace vcortex {

namespace {

using Json = nlohmann::json;

template <class Number>
void read_number(const Json& value, const std::string& key, Number& out) {
    if constexpr (std::is_integral_v<Number>) {
        if (!value.is_number_integer()) throw std::invalid_argument(key + " must be an integer");
        const auto n = value.get<std::int64_t>();
        if (n < std::numeric_limits<Number>::min() || n > std::numeric_limits<Number>::max()) {
            throw std::invalid_argument(key + " must be an integer in range");
        }
        out = static_cast<Number>(n);
    } else {
        if (!value.is_number()) throw std::invalid_argument(key + " must be a number");
        out = value.get<Number>();
    }
}

/// Moves one value out of the file, so that what is left at the end is not a setting.
void take(Json& value_of_path, const std::string& key, const Setting::Field& field) {
    std::string path = "/" + key;
    std::replace(path.begin(), path.end(), '.', '/');
    const auto found = value_of_path.find(path);
    if (found == value_of_path.end()) throw std::invalid_argument(key + " is missing");
    std::visit([&](auto* out) { read_number(*found, key, *out); }, field);
    value_of_path.erase(found);
}

Json parse(const std::string& text, bool ignore_comments) {
    try {
        return Json::parse(text, nullptr, true, ignore_comments);
    } catch (const Json::parse_error& e) {
        throw std::invalid_argument(std::string("not valid json: ") + e.what());
    }
}

void check(const ModelSettings& s) {
    if (const auto problem = validate(s)) throw std::invalid_argument(*problem);
}

Config read_config(const std::string& text) {
    // {"walls": {"door_max": 1.2}} becomes {"/walls/door_max": 1.2}
    Json value_of_path = parse(text, true).flatten();
    Config cfg;
    take(value_of_path, "model_period_s", &cfg.model_period_s);
    for (const Setting& setting : list_settings(cfg.model)) {
        take(value_of_path, setting.key, setting.field);
    }
    if (!value_of_path.empty()) {
        std::string key = value_of_path.begin().key().substr(1);
        std::replace(key.begin(), key.end(), '/', '.');
        throw std::invalid_argument(key + " is not a setting");
    }
    check(cfg.model);
    if (!(cfg.model_period_s > 0)) throw std::invalid_argument("model_period_s must be > 0");
    return cfg;
}

}  // namespace

Config load_config(const std::filesystem::path& file) {
    std::ifstream in(file);
    if (!in) throw std::runtime_error("load_config: cannot read " + file.string());
    std::ostringstream text;
    text << in.rdbuf();
    try {
        return read_config(text.str());
    } catch (const std::invalid_argument& e) {
        throw std::invalid_argument("load_config: " + file.string() + ": " + e.what());
    }
}

ModelSettings set_wall_height(const ModelSettings& current, const std::string& body) {
    const Json j = parse(body, false);
    if (!j.is_object() || j.size() != 1 || !j.contains("wall_height")) {
        throw std::invalid_argument("send only wall_height, such as {\"wall_height\": 2.7}");
    }
    ModelSettings next = current;
    read_number(j["wall_height"], "wall_height", next.wall_height);
    check(next);
    // the file holds the deployment's start value; a height sent here is the user's own
    next.wall_height_source = HeightSource::User;
    return next;
}

}  // namespace vcortex
