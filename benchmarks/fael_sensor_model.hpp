#pragma once
#include <array>
#include <cmath>

// Physical LiDAR configuration only. No map, frontier scoring or movement policy.
namespace fael_benchmark {
struct SensorModel {
  double mount_x=.15,mount_y=0.,roll=0.,pitch=.7853981633974483,yaw=0.;
  double minimum=.7,maximum=4.,elevation_min=-.122173,elevation_max=.907571;
  double horizontal_half_angle=3.141592653589793;
  std::array<double,3> origin(const std::array<double,3>& candidate,double heading)const {
    return {candidate[0]+std::cos(heading)*mount_x-std::sin(heading)*mount_y,
            candidate[1]+std::sin(heading)*mount_x+std::cos(heading)*mount_y,candidate[2]};
  }
  bool visible(const std::array<double,3>& sensor,const std::array<double,3>& target,
               double heading)const {
    const double x=target[0]-sensor[0],y=target[1]-sensor[1],z=target[2]-sensor[2];
    const double distance=std::sqrt(x*x+y*y+z*z);
    if(!std::isfinite(distance)||distance<minimum||distance>maximum)return false;
    // Inverse Rz(body heading + mount yaw) Ry(mount pitch) Rx(mount roll).
    const double c=std::cos(heading+yaw),s=std::sin(heading+yaw);
    const double bx=c*x+s*y,by=-s*x+c*y;
    const double sx=std::cos(pitch)*bx-std::sin(pitch)*z;
    const double yz=std::sin(pitch)*bx+std::cos(pitch)*z;
    const double sy=std::cos(roll)*by+std::sin(roll)*yz;
    const double sz=-std::sin(roll)*by+std::cos(roll)*yz;
    const double elevation=std::atan2(sz,std::hypot(sx,sy));
    return elevation>=elevation_min-1e-9&&elevation<=elevation_max+1e-9&&
           std::abs(std::atan2(sy,sx))<=horizontal_half_angle+1e-9;
  }
};
}
