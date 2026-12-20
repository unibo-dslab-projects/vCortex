#include "vcortex/app/state.hpp"

#include <utility>

namespace vcortex {

AppState::AppState(std::optional<std::string> offline_source) {
    status_.is_offline = offline_source.has_value();
    status_.name = std::move(offline_source).value_or("");
}

void AppState::begin_source(std::string name) {
    const std::lock_guard<std::mutex> lock(mutex_);
    status_.name = std::move(name);
    status_.is_connected = true;
    ++source_number_;
}

void AppState::end_source() {
    const std::lock_guard<std::mutex> lock(mutex_);
    status_.is_connected = false;
}

std::uint64_t AppState::source_number() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return source_number_;
}

bool AppState::is_current(std::uint64_t computed_for_source_number) const {
    return computed_for_source_number == source_number();
}

SourceStatus AppState::status() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return status_;
}

}  // namespace vcortex
