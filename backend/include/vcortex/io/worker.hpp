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

/// Struct representing a single model run output, already written in every format
struct ModelOutput {
    std::uint32_t run_id = 0, seq = 0;
    std::uint64_t generation = 0;  // the source generation it was computed in
    ModelReport report;
    std::map<std::string, std::string> by_format;  // format id -> bytes
};

/// One thread running run_model and every format writer when the map store changed
/// wakes on period, not per delta: a burst costs one run; new settings wake it at once
class ModelWorker {
public:
    // called on the worker thread after each run; a slow listener delays the next run
    using Listener = std::function<void(const std::shared_ptr<const ModelOutput>&)>;

    /// Creates the worker without starting its thread; each run reads the settings in use then,
    /// and on_output is called after each run.
    ModelWorker(MapStore& store, const CurrentSettings& settings, const AppState& state,
                double period_s, Listener on_output);
    /// Stops the thread before the worker goes away.
    ~ModelWorker();
    ModelWorker(const ModelWorker&) = delete;
    ModelWorker& operator=(const ModelWorker&) = delete;

    /// Starts the worker thread. Kept out of the constructor because the listener
    /// may use its owner, which is still being built.
    void start();
    /// Stops the worker thread and waits for it to end.
    void stop();

    /// Runs the model again on the same map at once, e.g. after new settings.
    void rerun();

    /// Returns the last output, shared and not copied, so a download and a broadcast read the same
    /// bytes.
    std::shared_ptr<const ModelOutput> latest() const;

    /// Forgets the last output; call it after AppState::begin_source, so a run still working on
    /// the old map is dropped too.
    void clear();

private:
    /// Runs the model once at start, then again on each period or wake-up, until stop.
    void loop();
    /// Runs the model and every format writer on the map, if the map changed since the last run.
    void run_once(const ModelSettings& settings);

    MapStore& store_;
    const CurrentSettings& settings_;
    const AppState& state_;
    const std::chrono::duration<double> period_;
    const Listener on_output_;

    mutable std::mutex mutex_;
    std::condition_variable wake_cv_;
    std::shared_ptr<const ModelOutput> latest_;
    bool wake_ = false, stop_ = false;
    std::thread thread_;
};

}  // namespace vcortex
