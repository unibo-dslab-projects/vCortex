#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include "first_run.hpp"
#include "floor_drawing.hpp"
#include "shipped_settings.hpp"
#include "vcortex/io/files/offline.hpp"
#include "vcortex/io/formats/json.hpp"
#include "vcortex/model/model.hpp"

namespace vcortex {
namespace {

constexpr double kCharacterMetres = 0.10;
// how far the mean of a cube moves when the lidar sees it again
constexpr float kMoveMetres = 0.002F;

int random_between(int low, int high, std::mt19937& random) {
    return std::uniform_int_distribution<int>(low, high)(random);
}

// the index of the last line at or before position
int room_between_lines(const std::vector<int>& lines, int position) {
    const auto after = std::upper_bound(lines.begin(), lines.end(), position);
    return std::clamp(static_cast<int>(after - lines.begin()) - 1, 0,
                      static_cast<int>(lines.size()) - 2);
}

// A drawing holds 2 x 2 points per 5 cm cube and height; the robot's map holds one.
bool is_first_of_its_cube(const LidarPoint& point) {
    constexpr float kSpacingMetres = 0.025F;
    const auto column = static_cast<int>(std::floor(point.position.x() / kSpacingMetres));
    const auto row = static_cast<int>(std::floor(point.position.y() / kSpacingMetres));
    return column % 2 == 0 && row % 2 == 0;
}

// Rooms of random size in a square, a door between neighbours, two desks and a few stray points
// in each. One survey per room, in the order the robot walks: along a row, then back the next.
std::vector<Survey> random_building(int rooms_per_side, std::mt19937& random) {
    std::vector<int> column_lines = {0};
    std::vector<int> row_lines = {0};
    for (int i = 0; i < rooms_per_side; ++i) {
        column_lines.push_back(column_lines.back() + random_between(26, 42, random));
        row_lines.push_back(row_lines.back() + random_between(26, 42, random));
    }
    const int width = column_lines.back() + 1;
    const int height = row_lines.back() + 1;
    std::vector<std::string> rows(static_cast<std::size_t>(height),
                                  std::string(static_cast<std::size_t>(width), '.'));
    const auto fill = [&rows](int row, int column, int row_count, int column_count, char symbol) {
        for (int i = row; i < row + row_count; ++i) {
            for (int j = column; j < column + column_count; ++j) {
                rows[static_cast<std::size_t>(i)][static_cast<std::size_t>(j)] = symbol;
            }
        }
    };
    for (const int line : row_lines) fill(line, 0, 1, width, '#');
    for (const int line : column_lines) fill(0, line, height, 1, '#');
    for (int i = 0; i < rooms_per_side; ++i) {
        for (int j = 0; j < rooms_per_side; ++j) {
            const auto row = static_cast<std::size_t>(i);
            const auto column = static_cast<std::size_t>(j);
            const int top = row_lines[row];
            const int left = column_lines[column];
            const int middle_row = (top + row_lines[row + 1]) / 2;
            const int middle_column = (left + column_lines[column + 1]) / 2;
            fill(top + 3, left + 3, random_between(4, 7, random), random_between(4, 7, random),
                 'd');
            fill(row_lines[row + 1] - 8, left + 2, random_between(4, 6, random), 5, 'd');
            fill(middle_row, middle_column, 1, 1, 'P');
            if (j > 0) fill(middle_row - 4, left, 9, 1, '.');
            if (i > 0) fill(top, middle_column - 4, 1, 9, '.');
        }
    }

    const test::FloorDrawing drawing = test::read_floor_drawing(rows);
    std::vector<Survey> rooms(static_cast<std::size_t>(rooms_per_side * rooms_per_side));
    const auto room_at = [&](double x, double y) -> Survey& {
        const int column =
            room_between_lines(column_lines, static_cast<int>(std::floor(x / kCharacterMetres)));
        const int row = room_between_lines(
            row_lines, height - 1 - static_cast<int>(std::floor(y / kCharacterMetres)));
        const int step = row % 2 == 0 ? column : rooms_per_side - 1 - column;
        return rooms[static_cast<std::size_t>(row * rooms_per_side + step)];
    };
    for (const LidarPoint& point : drawing.points) {
        if (!is_first_of_its_cube(point)) continue;
        room_at(point.position.x(), point.position.y()).snapshot.points.push_back(point);
    }
    for (const Pose& pose : drawing.poses) {
        Survey& room = room_at(pose.position.x(), pose.position.y());
        room.trajectory.push_back(pose);
        for (int i = 0; i < 5; ++i) {
            LidarPoint stray;
            stray.position = {static_cast<float>(pose.position.x()) +
                                  static_cast<float>(random_between(-12, 12, random)) * 0.1F,
                              static_cast<float>(pose.position.y()) +
                                  static_cast<float>(random_between(-12, 12, random)) * 0.1F,
                              static_cast<float>(random_between(10, 60, random)) * 0.1F};
            room.snapshot.points.push_back(stray);
        }
    }
    return rooms;
}

// Cuts a recorded map into parts, in the order the robot came near them.
std::vector<Survey> parts_along_the_path(const Survey& recorded, std::size_t part_count) {
    constexpr double kSeenFromMetres = 3.0;
    const Trajectory& path = recorded.trajectory;
    const auto part_of_pose = [&](std::size_t pose) { return pose * part_count / path.size(); };
    std::vector<Survey> parts(part_count);
    for (std::size_t i = 0; i < path.size(); ++i) {
        parts[part_of_pose(i)].trajectory.push_back(path[i]);
    }
    for (const LidarPoint& point : recorded.snapshot.points) {
        const Eigen::Vector3d position = point.position.cast<double>();
        const auto first_near = std::find_if(path.begin(), path.end(), [&](const Pose& pose) {
            return (pose.position - position).norm() < kSeenFromMetres;
        });
        // a point never that near came from afar: it goes with the first part
        const std::size_t part =
            first_near == path.end()
                ? 0
                : part_of_pose(static_cast<std::size_t>(first_near - path.begin()));
        parts[part].snapshot.points.push_back(point);
    }
    return parts;
}

struct LastRunTimes {
    std::size_t point_count = 0;
    std::size_t room_count = 0;
    double first_run_ms = 0.0;  // nothing remembered
    double next_run_ms = 0.0;   // with the memory of the runs before
};

// The robot finds the parts one by one, each in two goes. In each go every point of the part it
// is in moves a little, as when the lidar sees it again. Checks the twin after each go.
LastRunTimes check_growing_map(const std::vector<Survey>& parts, std::mt19937& random) {
    const ModelSettings& settings = test::shipped_settings();
    std::uniform_real_distribution<float> move(-kMoveMetres, kMoveMetres);
    OutlierFilter outlier_filter;
    Survey seen;
    LastRunTimes times;
    for (const Survey& part : parts) {
        const std::size_t part_start = seen.snapshot.points.size();
        seen.trajectory.insert(seen.trajectory.end(), part.trajectory.begin(),
                               part.trajectory.end());
        for (std::size_t go = 0; go < 2; ++go) {
            for (std::size_t i = go; i < part.snapshot.points.size(); i += 2) {
                seen.snapshot.points.push_back(part.snapshot.points[i]);
            }
            for (std::size_t i = part_start; i < seen.snapshot.points.size(); ++i) {
                seen.snapshot.points[i].position +=
                    Eigen::Vector3f(move(random), move(random), move(random));
            }

            ModelResult next = run_model(seen.snapshot, seen.trajectory, settings, outlier_filter);
            ModelResult first = test::first_run(seen.snapshot, seen.trajectory, settings);

            times = {seen.snapshot.points.size(), next.report.rooms, first.report.duration_ms,
                     next.report.duration_ms};
            next.report.duration_ms = first.report.duration_ms = 0.0;
            CAPTURE(seen.snapshot.points.size());
            CHECK(to_json(next) == to_json(first));
        }
    }
    return times;
}

void print_row(const std::string& map, const LastRunTimes& times) {
    std::cout << std::left << std::setw(28) << map << std::right << std::setw(10)
              << times.point_count << std::setw(7) << times.room_count << std::fixed
              << std::setprecision(0) << std::setw(14) << times.first_run_ms << std::setw(13)
              << times.next_run_ms << std::endl;
}

void print_header() {
    std::cout << std::left << std::setw(28) << "map" << std::right << std::setw(10) << "points"
              << std::setw(7) << "rooms" << std::setw(14) << "first run ms" << std::setw(13)
              << "next run ms" << std::endl;
}

}  // namespace

TEST_CASE("a building found room by room gives the twin of a run that remembers nothing") {
    std::mt19937 random(0);
    const LastRunTimes times = check_growing_map(random_building(2, random), random);
    CHECK(times.room_count == 4);
}

// slow, so only on request: docs/development.qd has the command
TEST_CASE("run time on many buildings" * doctest::skip()) {
    print_header();
    for (const int rooms_per_side : {1, 2, 4, 6, 8}) {
        for (unsigned int seed = 0; seed < 3; ++seed) {
            std::mt19937 random(seed);
            const std::vector<Survey> rooms = random_building(rooms_per_side, random);
            print_row("drawn, seed " + std::to_string(seed), check_growing_map(rooms, random));
        }
    }
}

TEST_CASE("run time on recorded maps" * doctest::skip()) {
    const char* maps_directory = std::getenv("VCORTEX_MAPS");
    REQUIRE_MESSAGE(maps_directory != nullptr, "set VCORTEX_MAPS to a folder with map.pcd files");
    print_header();
    for (const auto& entry : std::filesystem::recursive_directory_iterator(maps_directory)) {
        if (entry.path().filename() != "map.pcd") continue;
        INFO("map: ", entry.path().string());
        std::mt19937 random(0);
        const Survey recorded = load_offline(entry.path());
        const std::string name =
            entry.path().parent_path().lexically_relative(maps_directory).string();
        print_row(name, check_growing_map(parts_along_the_path(recorded, 5), random));
    }
}

}  // namespace vcortex
