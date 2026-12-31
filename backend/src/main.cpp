#include <cstdint>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "vcortex/app/store.hpp"
#include "vcortex/io/files/config.hpp"
#include "vcortex/io/files/offline.hpp"
#include "vcortex/io/web/messages/ingest.hpp"
#include "vcortex/io/web/server.hpp"

namespace {

using namespace vcortex;

// a saved pcd need not hold one point per 5 cm voxel: 0.1 mm keeps its points apart
constexpr double kOfflineVoxel = 0.0001;

// port 0 would let the system pick a random one
constexpr int kLowestPort = 1;

constexpr const char* kUsage =
    "usage: vcortex --config model.jsonc [--port 9002] [--map map.pcd]\n";

void load_map(MapStore& store, const std::filesystem::path& file) {
    const Survey in = load_offline(file);
    store.reset(kOfflineVoxel);
    store.put_map(in.snapshot.run_id, in.snapshot.seq, in.snapshot.points);
    store.put_poses(in.snapshot.run_id, in.trajectory);
}

int serve(std::uint16_t port, const std::filesystem::path& config_file,
          const std::optional<std::filesystem::path>& map_file) {
    const Config config = load_config(config_file);

    MapStore store;
    if (map_file) load_map(store, *map_file);

    std::optional<std::string> offline_source;
    if (map_file) offline_source = map_file->filename().string();
    const char* token_variable = std::getenv("VCORTEX_INGEST_TOKEN");
    const std::string token = token_variable ? token_variable : "";
    if (!map_file && !is_valid_token(token)) {
        std::cerr << "vcortex: set VCORTEX_INGEST_TOKEN to " << kMinTokenLength
                  << " or more letters and digits\n";
        return EXIT_FAILURE;
    }

    WebServer server(store, config, std::move(offline_source), token);
    server.run(port);
    return EXIT_SUCCESS;
}

}  // namespace

int main(int argc, char** argv) {
    std::uint16_t port = 9002;
    std::optional<std::filesystem::path> config_file, map_file;
    try {
        for (int i = 1; i < argc; ++i) {
            const std::string_view arg = argv[i];
            if (arg == "--port" && i + 1 < argc) {
                const int requested_port = std::stoi(argv[++i]);
                if (requested_port < kLowestPort ||
                    requested_port > std::numeric_limits<std::uint16_t>::max()) {
                    std::cerr << kUsage;
                    return EXIT_FAILURE;
                }
                port = static_cast<std::uint16_t>(requested_port);
            } else if (arg == "--config" && i + 1 < argc) {
                config_file = argv[++i];
            } else if (arg == "--map" && i + 1 < argc) {
                map_file = argv[++i];
            } else {
                std::cerr << kUsage;
                return EXIT_FAILURE;
            }
        }
        if (!config_file) {
            std::cerr << kUsage;
            return EXIT_FAILURE;
        }
        return serve(port, *config_file, map_file);
    } catch (const std::exception& e) {
        std::cerr << "vcortex: " << e.what() << '\n';
        return EXIT_FAILURE;
    }
}
