#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <cmath>

namespace ego_planner {
// XY distance to an occupied voxel's boundary, not its centre. The vertical
// stencil stays independent of the horizontal robot radius (stairs).
inline double voxelDistanceXY(const Eigen::Vector3d& p,
                              const Eigen::Vector3d& centre, double resolution,
                              Eigen::Vector3d& gradient) {
  Eigen::Vector2d delta = p.head<2>() - centre.head<2>();
  Eigen::Vector2d outside = (delta.cwiseAbs().array() - resolution * .5).max(0.);
  double distance = outside.norm();
  gradient.setZero();
  if (distance > 1e-12)
    for (int i = 0; i < 2; ++i)
      gradient[i] = std::copysign(outside[i] / distance, delta[i]);
  return distance;
}

// A B-spline derivative lies in its derivative-control-point convex hull.
// This bound works for loops and stationary endpoints as well as straight
// curves; endpoint chord length is NOT an upper bound on travelled distance.
template<class Spline, class Occupied>
bool splineClear(Spline& spline, double resolution, Occupied occupied,
                 double* first_collision = nullptr) {
  auto velocity = spline.getDerivative();
  const auto derivative = velocity.getControlPoint();
  double speed = 0.;
  for (int i = 0; i < derivative.cols(); ++i)
    speed = std::max(speed, derivative.col(i).norm());
  const double duration = spline.getTimeSum();
  if (!std::isfinite(duration) || duration < 0 || !std::isfinite(speed)) return false;
  const int count = std::max(1, static_cast<int>(std::ceil(
      duration / std::min(.02, resolution * .25 / std::max(speed, 1e-6)))));
  for (int i = 0; i <= count; ++i) {
    const double t = duration * i / count;
    const Eigen::Vector3d p = spline.evaluateDeBoorT(t);
    if (!p.allFinite() || occupied(p)) {
      if (first_collision) *first_collision = t;
      return false;
    }
  }
  return true;
}
} // namespace ego_planner
