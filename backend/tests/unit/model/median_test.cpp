#include <doctest/doctest.h>

#include "vcortex/model/median.hpp"

namespace vcortex {

TEST_CASE("the median is the middle value, the upper one for an even count") {
    CHECK(median({7.0}) == 7.0);
    CHECK(median({5.0, 1.0, 3.0}) == 3.0);
    CHECK(median({4.0, 1.0, 3.0, 2.0}) == 3.0);
}

}  // namespace vcortex
