#pragma once

#include <algorithm>
#include <cstddef>
#include <vector>

namespace vcortex {

/// values must not be empty. An even count gives the upper middle: off by one value at most, well
/// under the lidar noise.
// values by copy: nth_element reorders them
inline double median(std::vector<double> values) {
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::nth_element(values.begin(), middle, values.end());
    return *middle;
}

}  // namespace vcortex
