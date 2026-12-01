#pragma once

#include <Eigen/Core>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

namespace scan_planner {
// A steady-clock budget still expires while the ROS simulation clock is paused.
class SamplingBudget {
 public:
  SamplingBudget(int iterations, int samples, double seconds)
      : iterations_left_(iterations), max_samples_(samples),
        deadline_(std::chrono::steady_clock::now()+std::chrono::duration_cast<
            std::chrono::steady_clock::duration>(std::chrono::duration<double>(seconds))) {}
  bool sample(std::size_t count) {
    if(count>=static_cast<std::size_t>(max_samples_))reason="initialization_sample_limit";
    else if(std::chrono::steady_clock::now()>=deadline_)reason="initialization_timeout";
    return reason.empty();
  }
  bool iteration() {
    if(--iterations_left_<0)reason="initialization_iteration_limit";
    return sample(0);
  }
  std::string reason;
 private:
  int iterations_left_,max_samples_;
  std::chrono::steady_clock::time_point deadline_;
};

inline bool sampleRemainingArc(const std::vector<Eigen::Vector3d>& points,
    const std::vector<double>& arcs,const Eigen::Vector3d& target,
    double spacing,SamplingBudget& budget,std::vector<Eigen::Vector3d>& result,
    std::string& reason) {
  result.clear();
  if(points.size()<2 || points.size()!=arcs.size()) {reason="reuse_insufficient_points";return false;}
  for(std::size_t i=0;i<points.size();++i) {
    if(!points[i].allFinite() || !std::isfinite(arcs[i]) || arcs[i]<0.0 ||
       (i && arcs[i]<arcs[i-1])) {reason="reuse_invalid_arc";return false;}
  }
  if(arcs.front()!=0.0 || arcs.back()<=1e-9) {reason="reuse_zero_arc";return false;}
  if(!target.allFinite() || !std::isfinite(spacing) || spacing<=0.0) {
    reason="reuse_invalid_spacing";return false;
  }
  for(;;spacing/=1.5) {
    if(!budget.iteration()) {reason=budget.reason;return false;}
    result.clear();std::size_t id=0;
    for(double length=0.0;length<arcs.back();) {
      if(!budget.sample(result.size())) {reason=budget.reason;return false;}
      // Skip duplicate/zero-length segments; never subtract from unsigned size.
      while(id+1<arcs.size() && arcs[id+1]<=length)++id;
      if(id+1>=arcs.size()) {reason="reuse_arc_exhausted";return false;}
      const double span=arcs[id+1]-arcs[id];
      if(!(span>0.0)) {reason="reuse_invalid_arc";return false;}
      const double ratio=(length-arcs[id])/span;
      const Eigen::Vector3d point=(1.0-ratio)*points[id]+ratio*points[id+1];
      if(!point.allFinite()) {reason="reuse_nonfinite_sample";return false;}
      result.push_back(point);
      const double next=length+spacing;
      if(!std::isfinite(next) || !(next>length)) {reason="reuse_sampling_no_progress";return false;}
      length=next;
    }
    if(!budget.sample(result.size())) {reason=budget.reason;return false;}
    result.push_back(target);
    if(result.size()>=7)return true; // Cubic parameterization needs sufficient samples.
  }
}
} // namespace scan_planner
