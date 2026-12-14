#include <doctest/doctest.h>

#include <cstddef>
#include <string>
#include <vector>

#include "floor_drawing.hpp"
#include "vcortex/model/model.hpp"

namespace vcortex {
namespace {

using test::FloorDrawing;
using test::read_floor_drawing;

TEST_CASE("a glass room with one desk in the middle keeps its four walls") {
    // 2.8 x 2.8 m inside: the desk is the only thing above candidates.band_lo
    std::vector<std::string> rows(28, "g" + std::string(28, '.') + "g");
    for (std::size_t row = 12; row < 16; ++row) rows[row].replace(10, 8, 8, 'd');
    rows[22][14] = 'P';
    rows.insert(rows.begin(), std::string(30, 'g'));
    rows.push_back(std::string(30, 'g'));
    const FloorDrawing drawing = read_floor_drawing(rows);
    Snapshot snapshot;
    snapshot.points = drawing.points;

    const ModelResult result = run_model(snapshot, drawing.poses, ModelSettings{});

    REQUIRE(result.building.levels.size() == 1);
    CHECK(result.building.levels[0].walls.size() == 4);
    CHECK(result.building.levels[0].rooms.size() == 1);
}

TEST_CASE("weak returns past the glass do not move the wall out") {
    // 2.8 x 2.8 m inside, the east glass between x = 2.9 and 3.0
    std::vector<std::string> rows(28, "g" + std::string(28, '.') + "g");
    rows[14][14] = 'P';
    rows.insert(rows.begin(), std::string(30, 'g'));
    rows.push_back(std::string(30, 'g'));
    Snapshot snapshot;
    const FloorDrawing drawing = read_floor_drawing(rows);
    for (LidarPoint point : drawing.points) {
        point.intensity = 140.0F;
        snapshot.points.push_back(point);
        if (point.position.x() > 2.9F) {  // the same glass again, weak and 10 cm further out
            point.position.x() += 0.10F;
            point.intensity = 40.0F;
            snapshot.points.push_back(point);
        }
    }
    ModelSettings settings;
    settings.outline.min_intensity = 90.0;

    const ModelResult result = run_model(snapshot, drawing.poses, settings);

    double east_wall_x = 0.0;
    for (const Wall& wall : result.building.levels.at(0).walls) {
        east_wall_x = std::max({east_wall_x, wall.start.x(), wall.end.x()});
    }
    CHECK(east_wall_x == doctest::Approx(3.0).epsilon(0.01));
}

}  // namespace
}  // namespace vcortex
