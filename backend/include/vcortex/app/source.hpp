#pragma once

#include <string>

namespace vcortex {

class SourceAccess {
public:
    /// An empty token leaves everything open. It is allowed only offline, where there is no robot
    /// to protect; main checks that at start.
    explicit SourceAccess(std::string ingest_token);

    bool is_authorized(const std::string& presented_token) const;

private:
    std::string ingest_token_;
};

}  // namespace vcortex
