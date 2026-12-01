#pragma once

#include <algorithm>

namespace scan_planner {
// Validated positive tolerance/boundary_speed; max_speed may be zero (disabled).
// This is a ceiling on the native tracking command, never a minimum speed.
inline double arrivalSpeedCap(double distance, double tolerance,
                              double max_speed, double boundary_speed) {
  return std::min(max_speed, std::min(boundary_speed, max_speed) *
                            (std::max(0.0, distance) / tolerance));
}
inline double arrivalSlowdownDistance(double tolerance, double max_speed,
                                     double boundary_speed) {
  return max_speed > 0.0 ? tolerance * (max_speed / std::min(boundary_speed, max_speed))
                         : tolerance;
}
} // namespace scan_planner
