#pragma once
#include <algorithm>
#include <cmath>
#include <Eigen/Core>

namespace scan_planner {
inline double smoothFraction(double value) {
  const double x=std::clamp(value,0.,1.);
  return x*x*x*(10.+x*(-15.+6.*x));
}

// Rest-to-rest jerk-limited braking distance plus a tracking/replan delay.
// This is an upper speed boundary, never a minimum drive command.
inline double brakingDistance(double speed,double acceleration,double jerk,double delay) {
  speed=std::max(0.,speed);
  const double ramp=acceleration/jerk;
  const double duration=speed<=acceleration*ramp ?
      2.*std::sqrt(speed/jerk):speed/acceleration+ramp;
  return speed*(std::max(0.,delay)+duration*.5);
}
inline double terminalSpeed(double remaining,double maximum,double acceleration,double jerk,double delay) {
  if(remaining<=0.)return 0.;
  double low=0.,high=std::max(0.,maximum);
  for(int i=0;i<32;++i) {
    const double middle=(low+high)*.5;
    if(brakingDistance(middle,acceleration,jerk,delay)<=remaining)low=middle;
    else high=middle;
  }
  return low;
}

class CommandSmoother {
 public:
  Eigen::Vector2d velocity=Eigen::Vector2d::Zero(),acceleration=Eigen::Vector2d::Zero();
  void reset(const Eigen::Vector2d &value=Eigen::Vector2d::Zero()) {
    velocity=value;acceleration.setZero();
  }
  Eigen::Vector2d step(const Eigen::Vector2d &target,double limit,double jerk,double dt) {
    const Eigen::Vector2d error=target-velocity;
    const double distance=error.norm();
    Eigen::Vector2d desired=Eigen::Vector2d::Zero();
    if(distance>1e-12)desired=error/distance*std::min(limit,
        std::max(0.,std::sqrt(2.*jerk*distance)-jerk*dt*.5));
    Eigen::Vector2d change=desired-acceleration;
    if(change.norm()>jerk*dt)change*=jerk*dt/change.norm();
    const bool quiet_acceleration=acceleration.norm()<=jerk*dt;
    const Eigen::Vector2d next=acceleration+change;
    velocity+=(acceleration+next)*(.5*dt);
    acceleration=next;
    // Only remove sub-millimetre/s numerical chatter after the jerk ramp.
    if(distance<=jerk*dt*dt*.5 && quiet_acceleration && acceleration.norm()<=jerk*dt) {
      velocity=target;acceleration.setZero();
    }
    return velocity;
  }
};
}
