#include <doctest/doctest.h>

#include <limits>
#include <string>

#include "shipped_settings.hpp"
#include "vcortex/model/settings.hpp"

namespace vcortex {

TEST_CASE("the shipped settings are valid, settings never filled are not") {
    CHECK_FALSE(validate(test::shipped_settings()).has_value());
    CHECK(validate(ModelSettings{}).has_value());
}

TEST_CASE("a radius is limited in cells, not metres") {
    ModelSettings settings = test::shipped_settings();
    settings.objects.cell = 0.02;
    settings.objects.close_radius = 0.5;  // 25 cells: fine at the shipped cell, too wide here

    const auto problem = validate(settings);

    REQUIRE(problem.has_value());
    CHECK(problem->find("objects.close_radius") != std::string::npos);
}

TEST_CASE("a cell finer than the minimum is refused") {
    ModelSettings settings = test::shipped_settings();
    settings.objects.cell = 0.0001;

    const auto problem = validate(settings);

    REQUIRE(problem.has_value());
    CHECK(problem->find("objects.cell") != std::string::npos);
}

TEST_CASE("nan, inf and a huge neighbour count are refused") {
    ModelSettings not_a_number = test::shipped_settings();
    not_a_number.walls.thickness = std::numeric_limits<double>::quiet_NaN();
    ModelSettings infinite = test::shipped_settings();
    infinite.outline.max_reach = std::numeric_limits<double>::infinity();
    ModelSettings many_neighbours = test::shipped_settings();
    many_neighbours.outlier_mean_k = 500000;

    CHECK(validate(not_a_number).has_value());
    CHECK(validate(infinite).has_value());
    CHECK(validate(many_neighbours).has_value());
}

}  // namespace vcortex
