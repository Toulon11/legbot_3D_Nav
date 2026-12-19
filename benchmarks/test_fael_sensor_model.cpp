#include "fael_sensor_model.hpp"
#include <cassert>
#include <cmath>
int main(){
  fael_benchmark::SensorModel m;
  const std::array<double,3> at{0,0,.47};
  // A forward beam in the real tilted sensor frame points down 45 degrees.
  const double c=std::sqrt(.5);
  assert(m.visible(at,{2*c,0,.47-2*c},0));
  // Same geometry rotated around the body must preserve acceptance.
  assert(m.visible(at,{0,2*c,.47-2*c},M_PI/2));
  // Forward upward elevation 60 degrees becomes 105 degrees in the sensor.
  assert(!m.visible(at,{1,0,.47+std::sqrt(3.)},0));
  assert(!m.visible(at,{.1,0,.47},0));
  assert(!m.visible(at,{10,0,.47},0));
  // All rays of the actual profile, at several body headings, survive the
  // inverse mount transform; test the entire vertical field, not one beam.
  for(double heading:{0.,.7,2.3})for(int i=0;i<=31;++i)for(int j=0;j<72;++j){
    const double elevation=m.elevation_min+(m.elevation_max-m.elevation_min)*i/31.;
    const double azimuth=-M_PI+2*M_PI*j/72.;
    const double x=2*std::cos(elevation)*std::cos(azimuth);
    const double y=2*std::cos(elevation)*std::sin(azimuth),z=2*std::sin(elevation);
    const double bx=std::cos(m.pitch)*x+std::sin(m.pitch)*z;
    const double bz=-std::sin(m.pitch)*x+std::cos(m.pitch)*z;
    assert(m.visible(at,{std::cos(heading)*bx-std::sin(heading)*y,
        std::sin(heading)*bx+std::cos(heading)*y,at[2]+bz},heading));
  }
  auto shifted=m.origin({1,2,.47},M_PI/2);
  assert(std::abs(shifted[0]-1)<1e-9&&std::abs(shifted[1]-2.15)<1e-9);
  // Recover an upright VLP-16 by changing physical parameters alone.
  m.pitch=0;m.elevation_min=-M_PI/12;m.elevation_max=M_PI/12;
  assert(m.visible(at,{2,0,.47},0));
  assert(!m.visible(at,{2,0,2.47},0));
}
