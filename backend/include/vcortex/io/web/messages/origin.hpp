#pragma once

#include <string_view>

namespace vcortex {

/// Returns true if `origin` (the Origin header a browser sends) names
/// the same address as `host` (the Host header). An empty or
/// opaque ("null") origin, or an empty host, gives false.
/// A site whose name points at this server (DNS rebinding) still matches.
bool is_same_origin(std::string_view origin, std::string_view host);

}  // namespace vcortex
