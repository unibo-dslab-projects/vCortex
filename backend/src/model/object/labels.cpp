#include "vcortex/model/object/labels.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <queue>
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
        while (!to_visit.empty()) {
            const std::size_t cell_index = to_visit.front();
            to_visit.pop();
            for (const std::size_t neighbour_index : get_neighbour_indices(grid, cell_index)) {
                if (!marked_cells[neighbour_index] || labels[neighbour_index]) continue;
                labels[neighbour_index] = object_id;
                to_visit.push(neighbour_index);
            }
        }
    }
    return labels;
}

std::vector<std::uint32_t> assign_non_labelled_objects(
    const ObjectGrid& grid, const std::vector<std::uint32_t>& labels,
    const std::vector<std::uint32_t>& region_of_cell) {
    std::vector<std::uint32_t> filled_labels = labels;
    if (labels.empty()) return filled_labels;
    std::uint32_t max_object_id = *std::max_element(labels.begin(), labels.end());

    // every label spreads at once, so a cell joins the label fewest steps away
    std::queue<std::size_t> to_visit;
    for (std::size_t index = 0; index < labels.size(); ++index) {
        if (labels[index]) to_visit.push(index);
    }

    std::size_t next_leftover = 0;
    while (true) {
        if (to_visit.empty()) {
            while (next_leftover < labels.size() &&
                   (!region_of_cell[next_leftover] || filled_labels[next_leftover])) {
                ++next_leftover;
            }
            if (next_leftover == labels.size()) break;
            filled_labels[next_leftover] = ++max_object_id;
            to_visit.push(next_leftover);
        }
        const std::size_t cell_index = to_visit.front();
        to_visit.pop();
        for (const std::size_t neighbour_index : get_neighbour_indices(grid, cell_index)) {
            if (filled_labels[neighbour_index] || !region_of_cell[neighbour_index] ||
                region_of_cell[neighbour_index] != region_of_cell[cell_index]) {
                continue;
            }
            filled_labels[neighbour_index] = filled_labels[cell_index];
            to_visit.push(neighbour_index);
        }
    }
    return filled_labels;
}

}  // namespace vcortex
