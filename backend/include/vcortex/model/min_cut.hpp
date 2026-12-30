#pragma once

#include <cstddef>
#include <vector>

namespace vcortex {

/// Two items that belong together: putting them on different sides costs this much.
struct ItemPair {
    std::size_t first = 0, second = 0;
    double split_cost = 0.0;
};

/// Splits the items into an inside and an outside at the lowest total cost, and returns whether
/// each item is inside. inside_cost and outside_cost hold what each side costs per item; costs
/// are never negative. The answer is exact, and an item both sides cost the same is outside.
std::vector<bool> find_inside(const std::vector<double>& inside_cost,
                              const std::vector<double>& outside_cost,
                              const std::vector<ItemPair>& pairs);

}  // namespace vcortex
