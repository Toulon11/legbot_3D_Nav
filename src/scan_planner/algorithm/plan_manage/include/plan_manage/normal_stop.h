#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <limits>
#include <string>

namespace scan_planner {

// Limit the *vector* change, so diagonal stopping obeys the same acceleration
// bound as straight stopping. Snap only when this cycle can reach zero.
inline Eigen::Vector2d stopVelocity(const Eigen::Vector2d &velocity, double delta) {
  const double speed = velocity.norm();
  if (speed <= delta) return Eigen::Vector2d::Zero();
  return velocity * (1.0 - delta / speed);
}

// Body motion comes from successive poses, not optional/zero-filled Twist.
// Replayed, stale or out-of-order poses cannot advance the dwell interval.
class StopMotionEvidence {
 public:
  void observe(double stamp, double received, const std::string &frame,
               const Eigen::Vector3d &position, const Eigen::Quaterniond &orientation,
               double timeout) {
    if (!std::isfinite(stamp) || stamp <= 0.0 || !position.allFinite() ||
        !orientation.coeffs().allFinite() || orientation.norm() < 0.5) return;
    if (have_pose_ && stamp <= stamp_) return;
    const auto q = orientation.normalized();
    const double dt = stamp - stamp_;
    valid_ = have_pose_ && frame == frame_ && dt > 0.0 && dt <= timeout &&
             received >= received_ && received - received_ <= timeout;
    if (valid_) {
      linear_velocity = (position - position_) / dt;
      filtered_velocity += (1.0-std::exp(-dt/.10)) * (linear_velocity-filtered_velocity);
      linear_speed = linear_velocity.norm();
      const Eigen::AngleAxisd rotation(orientation_.conjugate()*q);
      angular_velocity=rotation.axis()*rotation.angle()/dt;
      filtered_angular_velocity += (1.0-std::exp(-dt/.10))*(angular_velocity-filtered_angular_velocity);
      angular_speed = angular_velocity.norm();
      valid_ = std::isfinite(linear_speed) && std::isfinite(angular_speed);
    }
    stamp_ = stamp; received_ = received; frame_ = frame;
    position_ = position; orientation_ = q; have_pose_ = true;
  }

  void resetDwell() { stable_since_ = last_considered_ = -1.0; }

  bool settled(double now, bool command_zero, double timeout,
               double max_linear, double max_angular, double dwell) {
    if (!command_zero || !valid_ || now < received_ || now - received_ > timeout ||
        linear_speed > max_linear || angular_speed > max_angular) {
      resetDwell();
      return false;
    }
    if (stamp_ <= last_considered_) return false;
    last_considered_ = stamp_;
    if (stable_since_ < 0.0) stable_since_ = stamp_;
    return stamp_ - stable_since_ >= dwell;
  }

  Eigen::Vector3d linear_velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d filtered_velocity = Eigen::Vector3d::Zero();
  double linear_speed = std::numeric_limits<double>::infinity();
  Eigen::Vector3d angular_velocity=Eigen::Vector3d::Zero();
  Eigen::Vector3d filtered_angular_velocity=Eigen::Vector3d::Zero();
  double angular_speed = std::numeric_limits<double>::infinity();

 private:
  bool have_pose_ = false, valid_ = false;
  double stamp_ = -1.0, received_ = -1.0;
  double stable_since_ = -1.0, last_considered_ = -1.0;
  std::string frame_;
  Eigen::Vector3d position_ = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation_ = Eigen::Quaterniond::Identity();
};
}  // namespace scan_planner
