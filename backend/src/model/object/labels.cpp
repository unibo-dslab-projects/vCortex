#include "vcortex/model/object/labels.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <queue>
#include <utility>
#include <vector>

#include "vcortex/model/geometry/grids.hpp"

namespace vcortex {

std::vector<std::uint32_t> label_objects(const ObjectGrid& grid,
                                         const std::vector<std::uint8_t>& marked_cells) {
    std::vector<std::uint32_t> labels(marked_cells.size(), 0);
    std::uint32_t object_id = 0;
    for (std::size_t index = 0; index < marked_cells.size(); ++index) {
        if (!marked_cells[index] || labels[index]) continue;
        labels[index] = ++object_id;
        std::queue<std::size_t> to_visit;
        to_visit.push(index);
        spread(grid, std::move(to_visit), [&](std::size_t, std::size_t to) {
            if (!marked_cells[to] || labels[to]) return false;
            labels[to] = object_id;
            return true;
        });
    }
    return labels;
}

std::vector<std::uint32_t> assign_non_labelled_objects(
    const ObjectGrid& grid, const std::vector<std::uint32_t>& labels,
    const std::vector<std::uint32_t>& region_of_cell) {
    std::vector<std::uint32_t> filled_labels = labels;
    if (labels.empty()) return filled_labels;
    std::uint32_t max_object_id = *std::max_element(labels.begin(), labels.end());

    const auto mark_if_reachable = [&](std::size_t from, std::size_t to) {
        if (filled_labels[to] || !region_of_cell[to] ||
            region_of_cell[to] != region_of_cell[from]) {
            return false;
        }
        filled_labels[to] = filled_labels[from];
        return true;
    };

    // every label spreads at once, so a cell joins the label fewest steps away
    std::queue<std::size_t> labelled_cells;
    for (std::size_t index = 0; index < labels.size(); ++index) {
        if (labels[index]) labelled_cells.push(index);
    }
    spread(grid, std::move(labelled_cells), mark_if_reachable);

    for (std::size_t index = 0; index < labels.size(); ++index) {
        if (!region_of_cell[index] || filled_labels[index]) continue;
        filled_labels[index] = ++max_object_id;
        std::queue<std::size_t> to_visit;
        to_visit.push(index);
        spread(grid, std::move(to_visit), mark_if_reachable);
    }
    return filled_labels;
}

}  // namespace vcortex
