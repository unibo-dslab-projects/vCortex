#pragma once

#include <functional>
#include <mutex>

#include "vcortex/model/settings.hpp"

namespace vcortex {

/// The model settings in use now, shared by the web server and the model worker.
class CurrentSettings {
public:
    /// Starts from the given settings, usually config/model.jsonc.
    explicit CurrentSettings(ModelSettings initial);

    /// Returns a copy of the settings in use now.
    ModelSettings get() const;

    /// Replaces the settings with change(current) and returns them. One lock covers the read and
    /// the write, so two updates at once never lose one. If change throws, the settings stay as
    /// they were and the error reaches the caller.
    ModelSettings update(const std::function<ModelSettings(const ModelSettings&)>& change);

private:
    mutable std::mutex mutex_;
    ModelSettings settings_;
};

}  // namespace vcortex
