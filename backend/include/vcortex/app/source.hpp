#pragma once

#include <string>

namespace vcortex {

/// Guards the map and the settings with the ingest token.
/// Live, only the token holder may send the map or change the settings. Offline there is no
/// robot to protect, so an empty token leaves the settings open.
class SourceAccess {
public:
    /// Takes the ingest token; an empty one is allowed only offline, which main checks at start.
    explicit SourceAccess(std::string ingest_token);

    /// Returns true if the presented token may send the map and change the settings.
    bool is_authorized(const std::string& presented_token) const;

private:
    std::string ingest_token_;
};

}  // namespace vcortex
