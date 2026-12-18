#include <doctest/doctest.h>

#include <string>

#include "vcortex/app/source.hpp"

namespace {

const std::string kIngestToken = "3f9c2a7e5b1d48e6a0c4f7b2d9e1a835";

}  // namespace

namespace vcortex {

TEST_CASE("only the exact ingest token is authorized") {
    const SourceAccess access(kIngestToken);

    CHECK(access.is_authorized(kIngestToken));
    CHECK_FALSE(access.is_authorized("3f9c2a7e5b1d48e6a0c4f7b2d9e1a836"));
    CHECK_FALSE(access.is_authorized(kIngestToken.substr(1)));
    CHECK_FALSE(access.is_authorized(""));
}

TEST_CASE("an empty ingest token, allowed only offline, authorizes anyone") {
    const SourceAccess access("");

    CHECK(access.is_authorized(""));
    CHECK(access.is_authorized(kIngestToken));
}

}  // namespace vcortex
