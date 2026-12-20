#include "vcortex/io/web/messages/origin.hpp"

#include <cstddef>

namespace vcortex {

bool is_same_origin(std::string_view origin, std::string_view host) {
    constexpr std::string_view kSchemeEnd = "://";
    const std::size_t scheme_end = origin.find(kSchemeEnd);
    if (host.empty() || scheme_end == std::string_view::npos) return false;

    return origin.substr(scheme_end + kSchemeEnd.size()) == host;
}

}  // namespace vcortex
