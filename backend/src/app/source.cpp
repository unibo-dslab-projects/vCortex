#include "vcortex/app/source.hpp"

#include <cstddef>
#include <utility>

namespace vcortex {

namespace {

// compares every character whatever the first mismatch, so the reply time does not reveal how
// much of a guess was right
bool tokens_match(const std::string& expected, const std::string& presented) {
    if (expected.size() != presented.size()) return false;

    unsigned char difference = 0;
    for (std::size_t index = 0; index < expected.size(); ++index) {
        difference |= static_cast<unsigned char>(expected[index] ^ presented[index]);
    }

    return difference == 0;
}

}  // namespace

SourceAccess::SourceAccess(std::string ingest_token) : ingest_token_(std::move(ingest_token)) {}

bool SourceAccess::is_authorized(const std::string& presented_token) const {
    return ingest_token_.empty() || tokens_match(ingest_token_, presented_token);
}

}  // namespace vcortex
