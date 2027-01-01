#include "vcortex/io/worker.hpp"

#include <exception>
#include <iostream>
#include <optional>
#include <utility>

#include "vcortex/io/formats/format.hpp"
#include "vcortex/io/web/messages/ingest.hpp"

namespace vcortex {

ModelWorker::ModelWorker(MapStore& store, const CurrentSettings& settings, const AppState& state,
                         double period_s, Listener on_output)
    : store_(store),
      settings_(settings),
      state_(state),
      period_(period_s),
      on_output_(std::move(on_output)) {}

ModelWorker::~ModelWorker() { stop(); }

void ModelWorker::start() {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (thread_.joinable()) return;
    stop_ = false;
    thread_ = std::thread([this] { loop(); });
}

void ModelWorker::stop() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    wake_cv_.notify_all();
    if (thread_.joinable()) thread_.join();
}

void ModelWorker::rerun() {
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        wake_ = true;
    }
    store_.touch();
    wake_cv_.notify_all();
}

std::shared_ptr<const ModelOutput> ModelWorker::latest() const {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!latest_ || !state_.is_current(latest_->source_number)) return nullptr;

    return latest_;
}

// checks once before the first wait, so offline mode has a model at start, not after a period
void ModelWorker::loop() {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!stop_) {
        lock.unlock();
        run_once(settings_.get());
        lock.lock();
        // settings sent during a run set wake_, so the next run follows at once: never more
        // than one run waiting
        wake_cv_.wait_for(lock, period_, [this] { return stop_ || wake_; });
        wake_ = false;
    }
}

void ModelWorker::run_once(const ModelSettings& settings) {
    const std::uint64_t source_number = state_.source_number();
    std::optional<Survey> copy = store_.take();
    if (!copy) return;
    // an exception leaving the thread would end the whole server; a failed run only loses
    // this output, and the next change runs again
    try {
        const ModelResult result =
            run_model(copy->snapshot, copy->trajectory, settings, outlier_filter_);
        auto out = std::make_shared<ModelOutput>();
        out->seq = result.building.seq;
        out->source_number = source_number;
        out->report = result.report;
        out->rooms_message = encode_rooms(result.building);
        for (const Format& format : formats()) {
            try {
                out->by_format.emplace(format.id, format.write(result));
            } catch (const std::exception& e) {
                std::cerr << "model worker: " << format.id << " failed: " << e.what() << '\n';
            }
        }
        std::shared_ptr<const ModelOutput> done = std::move(out);
        {
            const std::lock_guard<std::mutex> lock(mutex_);
            latest_ = done;
        }
        on_output_(done);
    } catch (const std::exception& e) {
        std::cerr << "model worker: run failed: " << e.what() << '\n';
    }
}

}  // namespace vcortex
