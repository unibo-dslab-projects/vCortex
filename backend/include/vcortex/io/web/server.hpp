#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>

#include "vcortex/app/settings.hpp"
#include "vcortex/app/source.hpp"
#include "vcortex/app/state.hpp"
#include "vcortex/app/store.hpp"
#include "vcortex/io/files/config.hpp"
#include "vcortex/io/web/viewer_budget.hpp"
#include "vcortex/io/worker.hpp"

namespace crow::websocket {
struct connection;  // NOLINT(readability-identifier-naming): crow's name
}

namespace vcortex {

// one port for every route: robot, browser and docker need only 9002
class WebServer {
public:
    /// With offline_source set (the saved map's name), /ingest refuses every source. The token
    /// guards /ingest and PUT /api/settings; an empty one, allowed only offline, leaves them open.
    WebServer(MapStore& store, const Config& config, std::optional<std::string> offline_source,
              std::string ingest_token);

    /// Blocks until SIGINT or SIGTERM.
    void run(std::uint16_t port);

private:
    using Connection = crow::websocket::connection;

    void publish(const std::shared_ptr<const ModelOutput>& output);

    void raw_open(Connection& conn);
    void raw_close(Connection& conn);
    void raw_send_map(const std::string& map_frame);
    void raw_send_delta(const std::string& delta_frame);

    void twin_open(Connection& conn);
    void twin_close(Connection& conn);

    void ingest_open(Connection& conn);
    void ingest_close(Connection& conn);
    void ingest_message(Connection& conn, const std::string& data, bool is_binary);
    void ingest_hello(Connection& conn, const std::string& text);
    void ingest_frame(Connection& conn, const std::string& bytes);

    MapStore& store_;
    AppState state_;
    const SourceAccess access_;

    CurrentSettings settings_;

    // also held while a frame is applied and sent, so a joining viewer sees each delta either
    // inside its full map or after it, never neither
    std::mutex clients_mutex_;
    std::map<Connection*, ViewerBudget> raw_;
    std::map<std::string, std::set<Connection*>> twin_;  // format id -> subscribers
    Connection* ingest_ = nullptr;  // the connection whose hello was accepted last

    // last member: its thread calls publish, which uses everything above
    ModelWorker worker_;
};

}  // namespace vcortex
