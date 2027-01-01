#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "vcortex/app/settings.hpp"
#include "vcortex/app/state.hpp"
#include "vcortex/app/store.hpp"
#include "vcortex/model/model.hpp"

namespace vcortex {

struct ModelOutput {
    std::uint32_t seq = 0;
    std::uint64_t source_number = 0;  // the source it was computed for
    ModelReport report;
    std::map<std::string, std::string> by_format;  // format id -> bytes
    std::string rooms_message;                     // for the source, see encode_rooms
};

/// Wakes on period, not per delta: a burst costs one run. New settings wake it at once.
class ModelWorker {
public:
    /// Called on the worker thread after each run; a slow listener delays the next run.
    using Listener = std::function<void(const std::shared_ptr<const ModelOutput>&)>;

    /// Does not start the thread. Each run reads the settings in use then.
    ModelWorker(MapStore& store, const CurrentSettings& settings, const AppState& state,
                double period_s, Listener on_output);
    ~ModelWorker();
    ModelWorker(const ModelWorker&) = delete;
    ModelWorker& operator=(const ModelWorker&) = delete;

    /// Not done by the constructor: the listener may use its owner, which is still being built.
    void start();
    /// Waits for the run in progress to end.
    void stop();

    /// Runs the model at once on the same map, e.g. after new settings.
    void rerun();

    /// Shared, not copied, so a download and a broadcast read the same bytes. Null before the first
    /// run and once a new source began.
    std::shared_ptr<const ModelOutput> latest() const;

private:
    void loop();
    void run_once(const ModelSettings& settings);

    MapStore& store_;
    const CurrentSettings& settings_;
    const AppState& state_;
    const std::chrono::duration<double> period_;
    const Listener on_output_;
    OutlierFilter outlier_filter_;  // only the worker thread uses it, so no lock

    mutable std::mutex mutex_;
    std::condition_variable wake_cv_;
    std::shared_ptr<const ModelOutput> latest_;
    bool wake_ = false, stop_ = false;
    std::thread thread_;
};

}  // namespace vcortex
