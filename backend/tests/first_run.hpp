#pragma once

#include "vcortex/model/model.hpp"

namespace vcortex::test {

/// A run with nothing remembered from earlier ones.
inline ModelResult first_run(const Snapshot& snapshot, const Trajectory& trajectory,
                             const ModelSettings& settings) {
    OutlierFilter outlier_filter;
    return run_model(snapshot, trajectory, settings, outlier_filter);
}

}  // namespace vcortex::test
