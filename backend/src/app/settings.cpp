#include "vcortex/app/settings.hpp"

namespace vcortex {

CurrentSettings::CurrentSettings(ModelSettings initial) : settings_(initial) {}

ModelSettings CurrentSettings::get() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    return settings_;
}

ModelSettings CurrentSettings::update(
    const std::function<ModelSettings(const ModelSettings&)>& change) {
    const std::lock_guard<std::mutex> lock(mutex_);
    settings_ = change(settings_);
    return settings_;
}

}  // namespace vcortex
