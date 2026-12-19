#pragma once
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <geometry_msgs/Pose.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <cmath>

// Frozen physical sensor calibration for the benchmark overlay. No terrain,
// frontier, graph or tour policy is supplied by the benchmark.
namespace tare_benchmark {
inline Eigen::Vector3d robot = Eigen::Vector3d::Zero();
inline double robot_yaw = 0.;
inline Eigen::Matrix3d robot_rotation=Eigen::Matrix3d::Identity();
inline Eigen::Vector3d measured_origin=Eigen::Vector3d::Zero();
inline double heading(const Eigen::Vector3d& candidate) {
  const auto d = candidate - robot;
  return d.head<2>().norm() < .01 ? robot_yaw : std::atan2(d.y(), d.x());
}
inline Eigen::Vector3d origin(const Eigen::Vector3d& candidate) {
  if((candidate-robot).norm()<.01)
    return candidate+robot_rotation*Eigen::Vector3d(.15,0,.15);
  const double a=heading(candidate);
  return candidate + Eigen::Vector3d(.15*std::cos(a),.15*std::sin(a),.15);
}
inline bool visible(const Eigen::Vector3d& point,const Eigen::Vector3d& candidate) {
  const Eigen::Vector3d diff=point-origin(candidate);
  const double range=diff.norm();
  if(!std::isfinite(range)||range<.7||range>4.)return false;
  const Eigen::Matrix3d body=(candidate-robot).norm()<.01 ? robot_rotation :
      Eigen::AngleAxisd(heading(candidate),Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Vector3d local=Eigen::AngleAxisd(-.7853981633974483,Eigen::Vector3d::UnitY()) *
      (body.transpose()*diff);
  const double elevation=std::atan2(local.z(),local.head<2>().norm());
  return elevation>=-.12217304763960307 && elevation<=.9075712110370514;
}
inline void update(const geometry_msgs::Pose& pose) {
  robot=Eigen::Vector3d(pose.position.x,pose.position.y,pose.position.z);
  const auto& q=pose.orientation;
  robot_rotation=Eigen::Quaterniond(q.w,q.x,q.y,q.z).normalized().toRotationMatrix();
  robot_yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
}
inline void frame_origin(const sensor_msgs::PointCloud2& cloud) {
  if(!cloud.width)return;
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud,"sensor_x"),y(cloud,"sensor_y"),z(cloud,"sensor_z");
  measured_origin=Eigen::Vector3d(*x,*y,*z);
}
}
