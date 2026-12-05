#pragma once
#include <Eigen/Core>
#include <vector>
namespace ego_planner {
struct ReferenceEntry {
  Eigen::Vector3d start;
  std::vector<Eigen::Vector3d> waypoints;
};
// An explicitly prepared PCT polyline already contains its geometric start.
// Do not prepend measured body Z as an extra millimetre-long vertical segment.
// Actual odometry remains the initial state of every LOCAL trajectory.
inline ReferenceEntry referenceEntry(const Eigen::Vector3d &actual,
    const std::vector<Eigen::Vector3d> &points,bool prepared) {
  if(prepared && points.size()>1)
    return {points.front(),{points.begin()+1,points.end()}};
  return {actual,points};
}
}
