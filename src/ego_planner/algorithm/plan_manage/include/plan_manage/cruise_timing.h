#pragma once
#include <plan_manage/reference_timing.h>
#include <bspline_opt/uniform_bspline.h>
#include <chrono>

namespace ego_planner {
inline double splineDerivativeBound(UniformBspline trajectory,int order) {
  for(int i=0;i<order;++i)trajectory=trajectory.getDerivative();
  return trajectory.getControlPoint().colwise().norm().maxCoeff();
}

// Retiming is optional: the already accepted EGO curve remains the fallback.
// The caller must check the COMPLETE candidate against its current body map.
inline bool cruiseTiming(UniformBspline original,double speed,double acceleration,double jerk,
                        double resolution,UniformBspline &candidate,const char **reason=nullptr) {
  const auto stage=[&](const char *value){if(reason)*reason=value;};
  stage("ineligible_geometry");
  const auto began=std::chrono::steady_clock::now();
  const double duration=original.getTimeSum();
  if(duration<.5 || original.getControlPoint().cols()>80)return false;
  auto velocity=original.getDerivative(),acc=velocity.getDerivative();
  std::vector<Eigen::Vector3d> points;
  const int intervals=std::max(8,std::min(40,int(std::ceil(original.getLength(.05)/.2))));
  for(int i=0;i<=intervals;++i) {
    const double t=duration*i/intervals;
    const auto p=original.evaluateDeBoorT(t),v=velocity.evaluateDeBoorT(t),a=acc.evaluateDeBoorT(t);
    // First enable flat straight/gentle segments; do not retime stairs or
    // sharp corners before validating their gait/curvature envelope.
    if(!p.allFinite() || std::abs(p.z()-original.evaluateDeBoorT(0.).z())>.02)return false;
    if(v.head<2>().norm()>.1 && std::abs(v.x()*a.y()-v.y()*a.x())/std::pow(v.head<2>().norm(),3)>.15)return false;
    points.push_back(p);
  }
  const Eigen::Vector3d v0=velocity.evaluateDeBoorT(0.),v1=velocity.evaluateDeBoorT(duration);
  const Eigen::Vector3d a0=acc.evaluateDeBoorT(0.),a1=acc.evaluateDeBoorT(duration);
  // Reserve numerical fitting headroom without altering the accepted splice.
  const double vlimit=std::max(speed*.97,std::max(v0.norm(),v1.norm()));
  const double alimit=std::max(acceleration*.9,std::max(a0.norm(),a1.norm()));
  stage("boundary_limits");
  if(vlimit>speed+1e-7 || alimit>acceleration+1e-7)return false;
  ReferenceTimingResult timed;timed.duration=duration;
  // On this short, nearly straight LOCAL segment, search duration of a C2
  // Hermite curve directly. Unlike globally stretching knots, its boundary
  // velocities and accelerations stay unchanged at every trial duration.
  for(double ratio:{.95,.90,.85,.80,.75,.70,.65,.60}) {
    auto poly=PolynomialTraj::one_segment_traj_gen(points.front(),v0,a0,points.back(),v1,a1,duration*ratio);
    poly.init();const std::vector<std::vector<double>> coef{poly.getCoef(0)[0],poly.getCoef(1)[0],poly.getCoef(2)[0]};
    if(derivativeBound(coef,duration*ratio,1)<=vlimit &&
       derivativeBound(coef,duration*ratio,2)<=alimit &&
       derivativeBound(coef,duration*ratio,3)<=jerk*.8) {
      timed.trajectory=poly;timed.duration=duration*ratio;
    }
  }
  stage("no_duration_improvement");
  if(timed.duration>=duration*.98)return false;
  const int segments=std::max(6,std::min(64,int(std::ceil(timed.duration/.15))));
  const double dt=timed.duration/segments;
  std::vector<Eigen::Vector3d> samples;
  for(int i=0;i<=segments;++i)samples.push_back(timed.trajectory.evaluate(i*dt));
  Eigen::MatrixXd controls;
  UniformBspline::parameterizeToBspline(dt,samples,{v0,v1,a0,a1},controls);
  if(!controls.allFinite())return false;
  // Least squares alone only approximately matches derivatives. Fix both
  // boundary triples analytically so position/velocity/acceleration agree.
  const auto setBoundary=[&](int middle,const Eigen::Vector3d &p,const Eigen::Vector3d &v,const Eigen::Vector3d &a) {
    controls.col(middle)=p-a*dt*dt/6.;
    controls.col(middle-1)=controls.col(middle)-v*dt+a*dt*dt/2.;
    controls.col(middle+1)=controls.col(middle)+v*dt+a*dt*dt/2.;
  };
  setBoundary(1,points.front(),v0,a0);setBoundary(controls.cols()-2,points.back(),v1,a1);
  candidate=UniformBspline(controls,3,dt);
  stage("spline_dynamics");
  if(splineDerivativeBound(candidate,1)>speed+1e-7 ||
     splineDerivativeBound(candidate,2)>acceleration+1e-7 ||
     splineDerivativeBound(candidate,3)>jerk+1e-7)return false;
  // Restrict refitting to the same local geometric corridor. This is an
  // additional shape check, never a replacement for obstacle admission.
  stage("shape_deviation");
  for(int i=0;i<=80;++i) {
    const Eigen::Vector3d p=candidate.evaluateDeBoorT(candidate.getTimeSum()*i/80.);
    double closest=std::numeric_limits<double>::infinity();
    for(size_t j=1;j<points.size();++j) {
      const auto d=(points[j]-points[j-1]).eval();
      const double u=std::clamp((p-points[j-1]).dot(d)/std::max(1e-12,d.squaredNorm()),0.,1.);
      closest=std::min(closest,(p-points[j-1]-d*u).norm());
    }
    if(closest>resolution*.25)return false;
  }
  stage("compute_budget");
  if(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count()>=5.)return false;
  stage("accepted");return true;
}
} // namespace ego_planner
