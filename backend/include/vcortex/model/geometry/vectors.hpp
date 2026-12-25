#pragma once

#include <vector>

#include <Eigen/Core>

namespace vcortex {

/// Added to a limit so that rounding does not push an equal value past it
inline constexpr double kRoundingMargin = 1e-9;

/// The axis a wall is across: X for a wall of constant x, which runs along y.
enum class Axis { X, Y };

/// How far across the wall the point lies.
double normal_of(Axis a, double x, double y);
/// Where along the wall the point lies.
double along_of(Axis a, double x, double y);
/// Whether [a0, a1] and [b0, b1] overlap; touching ends do not count.
bool overlaps(double a0, double a1, double b0, double b1);
/// polygon holds its corners in order.
bool inside(const Eigen::Vector2d& point, const std::vector<Eigen::Vector2d>& polygon);

}  // namespace vcortex
