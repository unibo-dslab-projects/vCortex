#include <doctest/doctest.h>

#include "vcortex/io/web/messages/origin.hpp"

namespace vcortex {

TEST_CASE("a page is accepted only from the address it connects to") {
    CHECK(is_same_origin("http://laptop:8080", "laptop:8080"));
    CHECK(is_same_origin("https://laptop", "laptop"));
    CHECK_FALSE(is_same_origin("https://evil.example", "laptop:8080"));
    CHECK_FALSE(is_same_origin("http://laptop:5173", "laptop:8080"));
}

TEST_CASE("a missing origin, an opaque one or a missing host is refused") {
    CHECK_FALSE(is_same_origin("", "laptop:8080"));
    CHECK_FALSE(is_same_origin("null", "laptop:8080"));
    CHECK_FALSE(is_same_origin("http://", ""));
}

}  // namespace vcortex
