#include <doctest/doctest.h>

#include <stdexcept>
#include <thread>

#include "vcortex/app/settings.hpp"

namespace {

constexpr int kUpdatesPerThread = 1000;

vcortex::ModelSettings with_one_more_neighbour(vcortex::ModelSettings settings) {
    ++settings.outlier_mean_k;
    return settings;
}

}  // namespace

namespace vcortex {

TEST_CASE("an update replaces the settings in use") {
    CurrentSettings settings{ModelSettings{}};

    const ModelSettings next = settings.update([](const ModelSettings& current) {
        ModelSettings changed = current;
        changed.wall_height = 3.0;
        return changed;
    });

    CHECK(next.wall_height == doctest::Approx(3.0));
    CHECK(settings.get().wall_height == doctest::Approx(3.0));
}

TEST_CASE("two threads updating at once lose no update") {
    ModelSettings initial;
    initial.outlier_mean_k = 0;
    CurrentSettings settings(initial);

    const auto add_many = [&settings] {
        for (int i = 0; i < kUpdatesPerThread; ++i) settings.update(with_one_more_neighbour);
    };
    std::thread first(add_many);
    std::thread second(add_many);
    first.join();
    second.join();

    CHECK(settings.get().outlier_mean_k == 2 * kUpdatesPerThread);
}

TEST_CASE("a change that throws leaves the settings as they were") {
    CurrentSettings settings{ModelSettings{}};

    CHECK_THROWS_AS(settings.update([](const ModelSettings&) -> ModelSettings {
        throw std::invalid_argument("wall_height must be in [1.5, 6]");
    }),
                    std::invalid_argument);
    CHECK(settings.get().wall_height == doctest::Approx(ModelSettings{}.wall_height));
}

}  // namespace vcortex
