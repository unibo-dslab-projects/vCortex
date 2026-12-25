#pragma once

#include <functional>
#include <mutex>

#include "vcortex/model/settings.hpp"

namespace vcortex {

class CurrentSettings {
public:
    explicit CurrentSettings(ModelSettings initial);

    ModelSettings get() const;

    /// One lock covers the read and the write, so two updates at once never lose one. If change
    /// throws, the settings stay as they were and the error reaches the caller.
    ModelSettings update(const std::function<ModelSettings(const ModelSettings&)>& change);

private:
    mutable std::mutex mutex_;
    ModelSettings settings_;
};

}  // namespace vcortex
