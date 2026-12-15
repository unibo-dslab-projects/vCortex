#include <doctest/doctest.h>

#include <cmath>
#include <vector>

#include <Eigen/Geometry>

#include "vcortex/model/align.hpp"

namespace vcortex {
namespace {

constexpr double kPi = 3.14159265358979323846;
// a turn too small to move a 10 m wall across one 5 cm bin scores the same, so the answer
// is only this close
const double kResolutionRadians = std::atan(0.05 / 10.0);

double radians_of(double degrees) { return degrees * kPi / 180.0; }

/// Cells every 5 cm along the walls of a 10 x 10 m square room centred on the origin,
/// turned by turn_degrees.
std::vector<Eigen::Vector2d> square_room_turned(double turn_degrees) {
    const Eigen::Rotation2Dd turn(radians_of(turn_degrees));
    std::vector<Eigen::Vector2d> cells;
    for (int step = 0; step <= 200; ++step) {
        const double along = -5.0 + step * 0.05;
        for (const Eigen::Vector2d& cell :
             {Eigen::Vector2d(along, -5.0), Eigen::Vector2d(along, 5.0),
              Eigen::Vector2d(-5.0, along), Eigen::Vector2d(5.0, along)}) {
            cells.push_back(turn * cell);
        }
    }
    return cells;
}

}  // namespace

TEST_CASE("a room already square to the axes needs no turn") {
    CHECK(std::abs(dominant_yaw(square_room_turned(0.0))) <= kResolutionRadians);
}

TEST_CASE("a room turned 30 degrees gives 0.5236 radians") {
    CHECK(std::abs(dominant_yaw(square_room_turned(30.0)) - 0.5236) <= kResolutionRadians);
}

TEST_CASE("a turn just below zero folds to just below 90 degrees") {
    CHECK(std::abs(dominant_yaw(square_room_turned(-1.0)) - radians_of(89.0)) <=
          kResolutionRadians);
}

TEST_CASE("fewer than two cells give no turn") {
    CHECK(dominant_yaw({}) == 0.0);
    CHECK(dominant_yaw({Eigen::Vector2d(1.0, 2.0)}) == 0.0);
}

}  // namespace vcortex
