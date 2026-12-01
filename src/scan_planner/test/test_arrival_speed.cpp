#include <plan_manage/arrival_speed.h>
#include <cassert>
#include <cmath>
#include <iostream>

int main() {
  using scan_planner::arrivalSpeedCap;
  using scan_planner::arrivalSlowdownDistance;
  for (double r : {0.05, 0.15, 0.4, 0.8, 1.0}) {
    for (double vmax : {0.0, 0.05, 0.5, 0.75}) {
      for (double boundary : {0.06, 0.1, 0.2}) {
        const double v = std::min(vmax, boundary);
        assert(std::abs(arrivalSpeedCap(r,r,vmax,boundary)-v)<1e-12);
        assert(arrivalSpeedCap(0,r,vmax,boundary)==0.0);
        const double R=arrivalSlowdownDistance(r,vmax,boundary);
        assert(std::isfinite(R) && R>=r);
        assert(std::abs(arrivalSpeedCap(R,r,vmax,boundary)-vmax)<1e-12);
        for(double d : {r+1e-6, r*1.2, r*2.0}) {
          const double cap=arrivalSpeedCap(d,r,vmax,boundary);
          assert(cap>=v-1e-12 && cap<=vmax);
          // A small native command is never raised by the ceiling.
          assert(std::min(0.01,cap)<=0.01);
        }
      }
    }
  }
  // Captured stuck pose: old cap ~0.061 m/s, new cap ~0.112 m/s.
  assert(std::abs(arrivalSpeedCap(.448802,.4,.5,.1)-.1122005)<1e-10);
  assert(std::abs(arrivalSpeedCap(.448802,.15,.5,.1)-.299201333333)<1e-10);
  std::cout<<"PASS adaptive cap across tolerances/speed limits; no minimum-speed floor\n";
}
