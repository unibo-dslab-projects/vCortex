#include <doctest/doctest.h>

#include <vector>

#include "vcortex/model/min_cut.hpp"

namespace vcortex {

TEST_CASE("items with nothing between them each take their cheaper side") {
    const std::vector<bool> is_inside = find_inside({1.0, 5.0, 2.0}, {4.0, 3.0, 2.0}, {});

    // the last one costs the same on both sides
    CHECK(is_inside == std::vector<bool>{true, false, false});
}

TEST_CASE("an item follows its neighbour when splitting costs more than its own wish") {
    // alone, the second item would be outside: it saves 2
    const std::vector<double> inside_cost = {0.0, 3.0};
    const std::vector<double> outside_cost = {9.0, 1.0};

    CHECK(find_inside(inside_cost, outside_cost, {{0, 1, 2.5}}) == std::vector<bool>{true, true});
    CHECK(find_inside(inside_cost, outside_cost, {{0, 1, 1.5}}) == std::vector<bool>{true, false});
}

TEST_CASE("the cut takes the cheapest place in a row of items") {
    const std::vector<double> inside_cost = {0.0, 0.0, 0.0, 9.0};
    const std::vector<double> outside_cost = {9.0, 0.0, 0.0, 0.0};
    const std::vector<ItemPair> pairs = {{0, 1, 3.0}, {1, 2, 1.0}, {2, 3, 2.0}};

    CHECK(find_inside(inside_cost, outside_cost, pairs) ==
          std::vector<bool>{true, true, false, false});
}

}  // namespace vcortex
