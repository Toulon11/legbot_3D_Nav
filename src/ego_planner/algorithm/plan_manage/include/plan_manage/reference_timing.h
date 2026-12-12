#pragma once

#include <iostream>
#include <traj_utils/polynomial_traj.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace ego_planner {

struct ReferenceTimingResult {
  PolynomialTraj trajectory;
  double duration=0., speed_bound=0., acceleration_bound=0., jerk_bound=0.;
  int iterations=0;
};

inline double binomial(int n,int k) {
  double value=1.;
  for(int i=1;i<=k;++i)value*=double(n-i+1)/i;
  return value;
}

inline double bezierBound(const std::vector<Eigen::Vector3d> &controls,int depth=0) {
  double bound=0.;
  for(const auto &p:controls)bound=std::max(bound,p.norm());
  const double endpoints=std::max(controls.front().norm(),controls.back().norm());
  if(depth>=4 || bound<=endpoints*1.01+1e-7)return bound;
  auto working=controls;std::vector<Eigen::Vector3d> left{working.front()},right{working.back()};
  for(size_t n=controls.size()-1;n>0;--n) {
    for(size_t i=0;i<n;++i)working[i]=(working[i]+working[i+1])*.5;
    left.push_back(working.front());right.push_back(working[n-1]);
  }
  std::reverse(right.begin(),right.end());
  return std::max(bezierBound(left,depth+1),bezierBound(right,depth+1));
}

// A polynomial derivative lies in the convex hull of its Bezier controls.
// These are conservative continuous-time bounds, not just sampled peaks.
inline double derivativeBound(const std::vector<std::vector<double>> &coef,
                              double duration,int derivative) {
  const int degree=int(coef[0].size())-1-derivative;
  std::vector<Eigen::Vector3d> controls;
  for(int k=0;k<=degree;++k) {
    Eigen::Vector3d control=Eigen::Vector3d::Zero();
    for(int i=0;i<=k;++i) {
      double multiplier=std::pow(duration,i)*binomial(k,i)/binomial(degree,i);
      for(int j=1;j<=derivative;++j)multiplier*=i+j;
      for(int axis=0;axis<3;++axis)
        control[axis]+=coef[axis][coef[axis].size()-1-i-derivative]*multiplier;
    }
    controls.push_back(control);
  }
  return bezierBound(controls);
}

inline ReferenceTimingResult timedReference(const std::vector<Eigen::Vector3d> &input,
    const Eigen::Vector3d &start_velocity,const Eigen::Vector3d &end_velocity,
    const Eigen::Vector3d &start_acceleration,const Eigen::Vector3d &end_acceleration,
    double speed,double acceleration,double jerk) {
  if(!(speed>0. && acceleration>0. && jerk>0.) ||
     !std::isfinite(speed+acceleration+jerk))throw std::invalid_argument("invalid reference limits");
  std::vector<Eigen::Vector3d> corners;
  for(const auto &point:input) {
    if(!point.allFinite())throw std::invalid_argument("nonfinite reference point");
    if(!corners.empty() && (point-corners.back()).norm()<1e-9)continue;
    // Only remove an exactly collinear interior point on the SAME segment.
    // Preserve every turn, reversal and change of grade, including tiny ones.
    while(corners.size()>1) {
      const auto a=(corners.back()-corners[corners.size()-2]).eval();
      const auto b=(point-corners.back()).eval();
      if(std::abs(a.z())>1e-10 || std::abs(b.z())>1e-10 ||
         a.dot(b)<=0. || a.cross(b).norm()>1e-10*a.norm()*b.norm())break;
      corners.pop_back();
    }
    corners.push_back(point);
  }
  if(corners.size()<2)throw std::invalid_argument("empty reference geometry");
  // Common distance samples eliminate arbitrary input point-count effects.
  // Original corners remain mandatory fit points; none are rounded/smoothed.
  double length=0.;
  for(size_t i=1;i<corners.size();++i)length+=(corners[i]-corners[i-1]).norm();
  const double spacing=std::max(.4,length/1000.);
  std::vector<Eigen::Vector3d> points{corners.front()};
  for(size_t i=1;i<corners.size();++i) {
    const int count=std::max(1,int(std::ceil((corners[i]-corners[i-1]).norm()/spacing)));
    for(int j=1;j<=count;++j)points.push_back(corners[i-1]+(corners[i]-corners[i-1])*(double(j)/count));
  }
  const int n=points.size();
  Eigen::MatrixXd positions(3,n);Eigen::VectorXd times(n-1);
  std::vector<double> distances(n-1),velocities(n,speed);
  for(int i=0;i<n;++i)positions.col(i)=points[i];
  for(int i=0;i<n-1;++i)distances[i]=(points[i+1]-points[i]).norm();
  for(int i=1;i<n-1;++i) {
    const auto a=(points[i]-points[i-1]).eval(),b=(points[i+1]-points[i]).eval();
    const double curvature=2.*(a.normalized()-b.normalized()).norm()/(a.norm()+b.norm());
    if(curvature>1e-8)velocities[i]=std::min(speed,std::sqrt(acceleration/curvature));
  }
  velocities.front()=start_velocity.norm();velocities.back()=end_velocity.norm();
  if(!start_velocity.allFinite() || !end_velocity.allFinite() ||
     !start_acceleration.allFinite() || !end_acceleration.allFinite() ||
     velocities.front()>speed+1e-7 || velocities.back()>speed+1e-7 ||
     start_acceleration.norm()>acceleration+1e-7 || end_acceleration.norm()>acceleration+1e-7)
    throw std::invalid_argument("infeasible reference boundary state");
  for(int i=1;i<n;++i)velocities[i]=std::min(velocities[i],std::sqrt(velocities[i-1]*velocities[i-1]+2.*acceleration*distances[i-1]));
  // Endpoint derivatives are prescribed, not silently replaced by the sweep.
  if(velocities.back()+1e-7<end_velocity.norm())throw std::invalid_argument("unreachable end velocity");
  for(int i=n-2;i>=0;--i)velocities[i]=std::min(velocities[i],std::sqrt(velocities[i+1]*velocities[i+1]+2.*acceleration*distances[i]));
  if(velocities.front()+1e-7<start_velocity.norm())throw std::invalid_argument("insufficient stopping distance");
  for(int i=0;i<n-1;++i) {
    const double sum=velocities[i]+velocities[i+1];
    times[i]=std::max(.01,sum>1e-7?2.*distances[i]/sum:2.*std::sqrt(distances[i]/acceleration));
  }
  ReferenceTimingResult result;
  for(int iteration=0;iteration<12;++iteration) {
    result.trajectory=n>2?PolynomialTraj::minSnapTraj(positions,start_velocity,end_velocity,
        start_acceleration,end_acceleration,times):PolynomialTraj::one_segment_traj_gen(
        points.front(),start_velocity,start_acceleration,points.back(),end_velocity,end_acceleration,times[0]);
    result.trajectory.init();result.iterations=iteration+1;
    const auto x=result.trajectory.getCoef(0),y=result.trajectory.getCoef(1),z=result.trajectory.getCoef(2);
    std::vector<double> scales(n-1,1.);
    result.speed_bound=result.acceleration_bound=result.jerk_bound=0.;
    double worst=1.;
    for(int i=0;i<n-1;++i) {
      const std::vector<std::vector<double>> coef{x[i],y[i],z[i]};
      const double v=derivativeBound(coef,times[i],1),a=derivativeBound(coef,times[i],2),j=derivativeBound(coef,times[i],3);
      if(!std::isfinite(v+a+j))throw std::runtime_error("nonfinite reference solution");
      result.speed_bound=std::max(result.speed_bound,v);
      result.acceleration_bound=std::max(result.acceleration_bound,a);
      result.jerk_bound=std::max(result.jerk_bound,j);
      scales[i]=std::max({1.,v/speed,std::sqrt(a/acceleration),std::cbrt(j/jerk)});
      worst=std::max(worst,scales[i]);
    }
    if(worst<=1.+1e-6) {result.duration=times.sum();return result;}
    auto expanded=scales;
    for(int i=0;i<n-1;++i)if(scales[i]>1.) {
      // Spread a local bottleneck slightly, without slowing an entire corridor.
      if(i)expanded[i-1]=std::max(expanded[i-1],std::sqrt(scales[i]));
      if(i+1<n-1)expanded[i+1]=std::max(expanded[i+1],std::sqrt(scales[i]));
    }
    for(int i=0;i<n-1;++i)if(expanded[i]>1.)times[i]*=expanded[i]*1.03;
  }
  throw std::runtime_error("reference timing iteration budget exhausted");
}
} // namespace ego_planner
