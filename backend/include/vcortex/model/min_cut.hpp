#pragma once

#include <cstddef>
#include <vector>

namespace vcortex {

struct ItemPair {
    std::size_t first = 0, second = 0;
    double split_cost = 0.0;
};

/// Splits the items at the lowest total cost; true means inside. Costs are never negative. An item
/// that costs the same on both sides is outside.
std::vector<bool> find_inside(const std::vector<double>& inside_cost,
                              const std::vector<double>& outside_cost,
                              const std::vector<ItemPair>& pairs);

}  // namespace vcortex
