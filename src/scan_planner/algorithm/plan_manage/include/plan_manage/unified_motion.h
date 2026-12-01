#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>
#include <Eigen/Core>
#include <ruckig/ruckig.hpp>

namespace scan_planner {
struct MotionLimits {
  double speed=.5, lateral=.25, yaw_speed=1.;
  double acceleration=.3, jerk=1., yaw_acceleration=2., yaw_jerk=4.;
};

// One command state survives geometry replans and terminal braking. Ruckig
// handles per-axis constraints; certification adds the translational norm.
// All positions here are integrals of BODY commands, not physical odometry.
class UnifiedMotion {
 public:
  using State=std::array<double,3>;
  using Trajectory=ruckig::Trajectory<3>;
  MotionLimits limits;
  State position{}, velocity{}, acceleration{};
  bool retained_previous=false;

  void reset() {position={};velocity={};acceleration={};have_plan_=false;elapsed_=0.;}

  bool step(State target,double dt) {
    retained_previous=false;
    if(!std::isfinite(dt) || dt<0. || dt>.5)return false;
    if(dt==0.)return true;
    const double norm=std::hypot(target[0],target[1]);
    if(norm>limits.speed && norm>0.) {target[0]*=limits.speed/norm;target[1]*=limits.speed/norm;}
    target[1]=std::clamp(target[1],-limits.lateral,limits.lateral);
    target[2]=std::clamp(target[2],-limits.yaw_speed,limits.yaw_speed);
    Trajectory candidate;
    bool valid=calculate(position,velocity,acceleration,target,candidate) && certify(candidate);
    if(!valid) {
      // Never clip velocity or reset acceleration to force a new bound.
      valid=calculate(position,velocity,acceleration,State{},candidate) && certify(candidate);
    }
    if(valid) {plan_=candidate;elapsed_=0.;have_plan_=true;}
    else if(!have_plan_)return false;
    else retained_previous=true;
    elapsed_+=dt;
    plan_.at_time(elapsed_,position,velocity,acceleration);
    return finite(position) && finite(velocity) && finite(acceleration);
  }

  bool stopped() const {return norm(velocity)<1e-8 && norm(acceleration)<1e-8;}

  // Returns full zero-speed/zero-acceleration stopping displacement, without
  // clipping measured overspeed. The result is a kinematic estimate, not a
  // guarantee about the learned actuator or collision-free swept volume.
  bool brakingTrajectory(const State &v,const State &a,Trajectory &t) const {
    return calculate(State{},v,a,State{},t) && std::isfinite(t.get_duration()) && t.get_duration()<=30.;
  }
  bool stopForecast(const State &v,const State &a,State &displacement,double &duration,double *travel=nullptr) const {
    Trajectory t;
    if(!calculate(State{},v,a,State{},t))return false;
    State final_v,final_a;
    duration=t.get_duration();
    if(!std::isfinite(duration) || duration>30.)return false;
    t.at_time(duration,displacement,final_v,final_a);
    if(travel) {
      *travel=0.;
      for(double at=0.;at<duration;at+=.02) {
        const double h=std::min(.02,duration-at);
        State pos,vel,acc;t.at_time(at+h*.5,pos,vel,acc);
        *travel+=std::hypot(vel[0],vel[1])*h+limits.acceleration*h*h*.25;
      }
    }
    return finite(displacement) && std::isfinite(duration);
  }

  bool certify(const Trajectory &t) const {
    const double duration=t.get_duration();
    if(!std::isfinite(duration) || duration<0. || duration>120.)return false;
    std::vector<double> times{0.,duration};
    const auto profiles=t.get_profiles();
    for(const auto &p:profiles[0]) {
      if(p.brake.duration>0.) {times.push_back(p.brake.t[0]);times.push_back(p.brake.duration);}
      for(double time:p.t_sum)times.push_back(p.brake.duration+time);
    }
    std::sort(times.begin(),times.end());
    times.erase(std::unique(times.begin(),times.end(),[](double a,double b){return std::abs(a-b)<1e-10;}),times.end());
    auto valid=[&](double time) {
      State p,v,a,j;size_t section;t.at_time(std::max(0.,time),p,v,a,j,section);
      constexpr double eps=2e-7;
      return finite(v) && finite(a) && finite(j) &&
        std::hypot(v[0],v[1])<=limits.speed+eps && std::abs(v[1])<=limits.lateral+eps &&
        std::abs(v[2])<=limits.yaw_speed+eps && std::hypot(a[0],a[1])<=limits.acceleration+eps &&
        std::abs(a[2])<=limits.yaw_acceleration+eps && std::hypot(j[0],j[1])<=limits.jerk+eps &&
        std::abs(j[2])<=limits.yaw_jerk+eps;
    };
    for(size_t i=0;i<times.size();++i) {
      const double begin=times[i];if(begin<0. || begin>duration+1e-8)continue;
      if(!valid(begin))return false;
      if(i+1==times.size())continue;
      const double length=std::min(duration,times[i+1])-begin;if(length<=1e-10)continue;
      State p,v,a,j,mid_v,mid_a;size_t section;
      t.at_time(begin,p,v,a);
      t.at_time(begin+length*.5,p,mid_v,mid_a,j,section);
      // On each union-of-switch-times interval velocity is quadratic. Check
      // exact norm extrema (cubic roots), not a coarse temporal sampling.
      const double va=v[0]*a[0]+v[1]*a[1];
      const double aa=a[0]*a[0]+a[1]*a[1];
      const double vj=v[0]*j[0]+v[1]*j[1];
      const double aj=a[0]*j[0]+a[1]*j[1];
      const double jj=j[0]*j[0]+j[1]*j[1];
      for(double root:ruckig::roots::solve_cubic(.5*jj,1.5*aj,aa+vj,va))
        if(root>0. && root<length && !valid(begin+root))return false;
      for(size_t axis:{1u,2u})
        if(std::abs(j[axis])>1e-12) {
          const double root=-a[axis]/j[axis];
          if(root>0. && root<length && !valid(begin+root))return false;
        }
    }
    return true;
  }

 private:
  Trajectory plan_;
  bool have_plan_=false;
  double elapsed_=0.;
  static bool finite(const State &s) {return std::all_of(s.begin(),s.end(),[](double x){return std::isfinite(x);});}
  static double norm(const State &s) {return std::sqrt(s[0]*s[0]+s[1]*s[1]+s[2]*s[2]);}
  bool calculate(const State &p,const State &v,const State &a,const State &target,Trajectory &t) const {
    if(!finite(p) || !finite(v) || !finite(a) || !finite(target))return false;
    ruckig::InputParameter<3> input;
    input.control_interface=ruckig::ControlInterface::Velocity;
    input.current_position=p;input.current_velocity=v;input.current_acceleration=a;
    input.target_velocity=target;input.target_acceleration={0.,0.,0.};
    const double divisor=std::sqrt(2.);
    input.max_acceleration={limits.acceleration/divisor,limits.acceleration/divisor,limits.yaw_acceleration};
    input.max_jerk={limits.jerk/divisor,limits.jerk/divisor,limits.yaw_jerk};
    ruckig::Ruckig<3> calculator;
    try {return calculator.calculate(input,t)>=ruckig::Result::Working;}
    catch(const std::exception&) {return false;}
  }
};
} // namespace scan_planner
