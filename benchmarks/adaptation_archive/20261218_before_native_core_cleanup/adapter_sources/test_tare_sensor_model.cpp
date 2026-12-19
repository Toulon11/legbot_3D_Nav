#include "tare_sensor_model.hpp"
#include <cassert>
#include <iostream>

int main() {
  geometry_msgs::Pose pose;pose.orientation.w=1.;tare_benchmark::update(pose);
  const Eigen::Vector3d body(0,0,0),sensor(.15,0,.15);
  auto ray=[&](double r,double elevation) -> Eigen::Vector3d {
    return sensor+Eigen::AngleAxisd(M_PI/4,Eigen::Vector3d::UnitY())*
        Eigen::Vector3d(r*std::cos(elevation),0,r*std::sin(elevation));
  };
  // A real tilted ray can see the floor; the old upright +/-12deg gate cannot.
  const Eigen::Vector3d floor_ray=ray(2.,0.);
  assert(tare_benchmark::visible(floor_ray,body));
  assert(!tare_benchmark::visible(ray(.69,0.),body));
  assert(!tare_benchmark::visible(ray(4.01,0.),body));
  assert(!tare_benchmark::visible(ray(2.,-.13),body));
  assert(!tare_benchmark::visible(ray(2.,.92),body));
  // Rotating the robot and the scene together must preserve physical FOV.
  const auto rotation=Eigen::AngleAxisd(M_PI/2,Eigen::Vector3d::UnitZ());
  pose.orientation.z=std::sin(M_PI/4);pose.orientation.w=std::cos(M_PI/4);
  tare_benchmark::update(pose);
  assert(tare_benchmark::visible(rotation*floor_ray,body));
  // Real roll/pitch must move the mounted origin and beam, including height.
  Eigen::Quaterniond q(Eigen::AngleAxisd(.2,Eigen::Vector3d::UnitX()));
  pose.orientation.x=q.x();pose.orientation.y=q.y();pose.orientation.z=q.z();pose.orientation.w=q.w();
  tare_benchmark::update(pose);
  assert(tare_benchmark::visible(q*floor_ray,body));
  assert((tare_benchmark::origin(body)-q*sensor).norm()<1e-9);
  std::cout<<"TARE physical mounting/FOV/range/rotation calibration passed\n";
}
