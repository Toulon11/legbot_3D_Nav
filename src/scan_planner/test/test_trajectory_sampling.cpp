#include <plan_manage/trajectory_sampling.h>
#include <cassert>
#include <iostream>
#include <limits>
#include <thread>

int main() {
  using namespace scan_planner;
  const Eigen::Vector3d a(0,0,0),b(.1886,0,0);
  std::vector<Eigen::Vector3d> result;
  std::string reason;
  const auto sample=[&](const std::vector<Eigen::Vector3d>& points,
                        const std::vector<double>& arcs,double spacing=0.2) {
    reason.clear();SamplingBudget budget(32,4096,.5);
    return sampleRemainingArc(points,arcs,b,spacing,budget,result,reason);
  };
  assert(!sample({},{}));
  assert(!sample({a},{0}));assert(reason=="reuse_insufficient_points");
  assert(!sample({a,a},{0,0}));assert(reason=="reuse_zero_arc");
  assert(!sample({a,b},{0,std::numeric_limits<double>::quiet_NaN()}));
  assert(!sample({a,b},{0,-1.}));
  assert(sample({a,a,b},{0,0,.1886}));
  assert(result.size()>=7 && result.front().isApprox(a) && result.back().isApprox(b));
  for(const auto& p:result)assert(p.allFinite() && p.x()>=0 && p.x()<=.1886);
  assert(!sample({a,b},{0,.1886},std::numeric_limits<double>::infinity()));
  SamplingBudget iterations(1,4096,.5);reason.clear();
  assert(!sampleRemainingArc({a,b},{0,.1886},b,.2,iterations,result,reason));
  assert(reason=="initialization_iteration_limit");
  SamplingBudget samples(32,7,.5);reason.clear();
  assert(!sampleRemainingArc({a,b},{0,.1886},b,1e-6,samples,result,reason));
  assert(reason=="initialization_sample_limit");
  SamplingBudget time(32,4096,.000001);
  std::this_thread::sleep_for(std::chrono::milliseconds(1));
  assert(!time.iteration() && time.reason=="initialization_timeout");
  std::cout<<"PASS single/zero/duplicate/nonfinite arcs and bounded progress/time/samples\n";
}
