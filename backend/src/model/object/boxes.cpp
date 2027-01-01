#include "vcortex/model/object/boxes.hpp"

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "vcortex/model/geometry/grids.hpp"
#include "vcortex/model/object/labels.hpp"

namespace vcortex {

namespace {

// the smallest box around the cells of each label, at index label
std::vector<Eigen::AlignedBox2i> bounds_of_labels(const ObjectGrid& grid,
                                                  const std::vector<std::uint32_t>& labels) {
    std::vector<Eigen::AlignedBox2i> bounds(*std::max_element(labels.begin(), labels.end()) + 1);
    for (int row = 0; row < grid.height; ++row) {
        for (int column = 0; column < grid.width; ++column) {
            bounds[labels[at(grid, column, row)]].extend(Eigen::Vector2i(column, row));
        }
    }
    return bounds;
}

// finds the largest rectangle of unboxed cells within bounds: a stack of rising column heights
// closes, at each drop, the widest rectangle of the height that ends
Eigen::AlignedBox2i find_largest_full_rectangle(const ObjectGrid& grid,
                                                const Eigen::AlignedBox2i& bounds,
                                                const std::vector<std::uint8_t>& is_unboxed) {
    const int left = bounds.min().x();
    const int right = bounds.max().x();
    // one extra column of height 0 closes every rectangle still open at the row end
    std::vector<int> unboxed_cells_stacked_up_to_row(static_cast<std::size_t>(right - left) + 2, 0);
    const auto bar_of = [&](int column) -> int& {
        return unboxed_cells_stacked_up_to_row[static_cast<std::size_t>(column - left)];
    };
    Eigen::AlignedBox2i largest;
    int largest_area = 0;
    for (int row = bounds.min().y(); row <= bounds.max().y(); ++row) {
        for (int column = left; column <= right; ++column) {
            bar_of(column) = is_unboxed[at(grid, column, row)] ? bar_of(column) + 1 : 0;
        }
        // columns whose rectangle can still grow right; their bars rise from bottom to top
        std::vector<int> open_columns;
        for (int column = left; column <= right + 1; ++column) {
            while (!open_columns.empty() && bar_of(open_columns.back()) >= bar_of(column)) {
                const int rectangle_height = bar_of(open_columns.back());
                open_columns.pop_back();
                // the columns between the one left on the stack and this one were taller: popped
                const int first_column = open_columns.empty() ? left : open_columns.back() + 1;
                const int area = rectangle_height * (column - first_column);
                if (area > largest_area) {
                    largest_area = area;
                    largest = Eigen::AlignedBox2i(
                        Eigen::Vector2i(first_column, row - rectangle_height + 1),
                        Eigen::Vector2i(column - 1, row));
                }
            }
            open_columns.push_back(column);
        }
    }
    return largest;
}

bool is_too_thin(const Eigen::AlignedBox2i& box, int min_side_cells) {
    return box.isEmpty() || box.sizes().minCoeff() + 1 < min_side_cells;
}

}  // namespace

BoxPieces split_into_boxes(const ObjectGrid& grid, const std::vector<std::uint32_t>& labels,
                           int min_side_cells) {
    BoxPieces pieces;
    pieces.labels.assign(labels.size(), 0);
    if (labels.empty()) return pieces;

    const std::vector<Eigen::AlignedBox2i> bounds_of_piece = bounds_of_labels(grid, labels);
    // right only within the bounds of the current piece, which can hold cells of other pieces
    std::vector<std::uint8_t> is_unboxed(labels.size(), 0);
    for (std::uint32_t piece = 1; piece < bounds_of_piece.size(); ++piece) {
        const Eigen::AlignedBox2i& bounds = bounds_of_piece[piece];
        for (int row = bounds.min().y(); row <= bounds.max().y(); ++row) {
            for (int column = bounds.min().x(); column <= bounds.max().x(); ++column) {
                const std::size_t index = at(grid, column, row);
                is_unboxed[index] = labels[index] == piece;
            }
        }
        for (Eigen::AlignedBox2i box = find_largest_full_rectangle(grid, bounds, is_unboxed);
             !is_too_thin(box, min_side_cells);
             box = find_largest_full_rectangle(grid, bounds, is_unboxed)) {
            pieces.boxes.push_back(box);
            const auto box_label = static_cast<std::uint32_t>(pieces.boxes.size());
            for (int row = box.min().y(); row <= box.max().y(); ++row) {
                for (int column = box.min().x(); column <= box.max().x(); ++column) {
                    pieces.labels[at(grid, column, row)] = box_label;
                    is_unboxed[at(grid, column, row)] = 0;
                }
            }
        }
    }

    // the pieces are the regions, so a leftover cell only joins a box of its own piece
    pieces.labels = assign_non_labelled_objects(grid, pieces.labels, labels);

    // labels past the boxes found are pieces too thin for one: their box bounds their cells
    const std::vector<Eigen::AlignedBox2i> bounds_of_box = bounds_of_labels(grid, pieces.labels);
    for (std::size_t label = pieces.boxes.size() + 1; label < bounds_of_box.size(); ++label) {
        pieces.boxes.push_back(bounds_of_box[label]);
    }
    return pieces;
}

}  // namespace vcortex
