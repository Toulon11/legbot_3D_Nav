#include <iostream>
#include <plan_manage/reference_entry.h>
#include <traj_utils/polynomial_traj.h>
#include <cassert>
#include <cmath>
#include <algorithm>

struct Metrics {double speed=0.,arc=0.;};
Metrics measure(const ego_planner::ReferenceEntry &entry) {
  std::vector<Eigen::Vector3d> points{entry.start};
  for(const auto &p:entry.waypoints)if((p-points.back()).norm()>.001)points.push_back(p);
  assert(points.size()>=2);
  Eigen::MatrixXd pos(3,points.size());Eigen::VectorXd times(points.size()-1);
  for(int i=0;i<points.size();++i)pos.col(i)=points[i];
  for(int i=0;i<times.size();++i)times[i]=std::max(.001,(points[i+1]-points[i]).norm());
  times[0]*=2.;times[times.size()-1]*=2.;
  auto traj=points.size()>2?PolynomialTraj::minSnapTraj(pos,Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),times):PolynomialTraj::one_segment_traj_gen(points.front(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),points.back(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),times[0]);
  traj.init();Metrics result;Eigen::Vector3d previous=traj.evaluate(0.);
  for(double t=0.;t<traj.getTimeSum();t+=.0002) {
    const auto p=traj.evaluate(t);assert(p.allFinite());
    result.arc+=(p-previous).norm();previous=p;
    result.speed=std::max(result.speed,traj.evaluateVel(t).norm());
  }
  assert((traj.evaluate(traj.getTimeSum())-points.back()).norm()<1e-6);
  return result;
}
int main() {
  Eigen::Vector3d actual(0.,0.,.32380837);
  for(double dz:{.0011,.002,.005,.01,.02}) {
    const std::vector<Eigen::Vector3d> original{{0.,0.,actual.z()+dz},{-.23811028,-.09373286,.325},{-.43811028,-.29373286,.326}};
    const auto prepared=ego_planner::referenceEntry(actual,original,true);
    const auto legacy=ego_planner::referenceEntry(actual,original,false);
    assert(prepared.start==original.front() && prepared.waypoints.size()==2);
    assert(prepared.waypoints[0]==original[1] && prepared.waypoints.back()==original.back());
    assert(legacy.start==actual && legacy.waypoints==original);
    auto before=measure(legacy),after=measure(prepared);
    std::cout<<"dz="<<dz<<" before_speed="<<before.speed<<" after_speed="<<after.speed<<" before_arc="<<before.arc<<" after_arc="<<after.arc<<'\n';
    assert(after.speed<before.speed*.6 && after.arc<before.arc);
  }
  const std::vector<Eigen::Vector3d> stair{{0.,0.,.32},{.2,0.,.47},{.2,.2,.62}};
  const auto entry=ego_planner::referenceEntry(actual,stair,true);
  assert(entry.start==stair[0] && entry.waypoints[0]==stair[1] && entry.waypoints[1]==stair[2]);
  // A real point goal (including native recovery) always starts at odometry.
  const auto point=ego_planner::referenceEntry(actual,{stair.back()},true);
  assert(point.start==actual && point.waypoints.size()==1);
}
