#pragma once

#include <string_view>

namespace vcortex {

/// False for an empty or opaque ("null") origin, and for an empty host.
/// A site whose name points at this server (DNS rebinding) still matches.
bool is_same_origin(std::string_view origin, std::string_view host);

}  // namespace vcortex
