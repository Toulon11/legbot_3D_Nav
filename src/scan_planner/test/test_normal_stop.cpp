#include <plan_manage/normal_stop.h>
#include <cassert>

int main() {
  using namespace scan_planner;
  Eigen::Vector2d v(0.12, 0.16);
  const auto next = stopVelocity(v, 0.03);
  assert(std::abs((next-v).norm()-0.03)<1e-12);
  assert(next.dot(v)>0.0);
  assert(stopVelocity(next, 0.3).isZero());
  assert(stopVelocity(Eigen::Vector2d::Zero(), .01).isZero());

  StopMotionEvidence motion;
  auto sample = [&](double t, double x=0.0, double pitch=0.0) {
    motion.observe(t,t,"map",Eigen::Vector3d(x,0.,0.),
        Eigen::Quaterniond(Eigen::AngleAxisd(pitch,Eigen::Vector3d::UnitY())),.3);
  };
  auto settled = [&](double t) {return motion.settled(t,true,.3,.03,.1,.15);};
  sample(1.); assert(!settled(1.));  // One pose cannot prove zero motion.
  sample(1.05); assert(!settled(1.05));
  assert(!settled(1.21));           // Timers/replayed poses cannot earn dwell.
  sample(1.05); assert(!settled(1.22));
  sample(1.22); assert(settled(1.22));
  assert(!settled(1.6));            // Stale measurement resets the dwell.
  sample(1.65); assert(!settled(1.65));
  sample(1.7,0.01); assert(!settled(1.7)); // Motion despite zero input Twist.
  sample(1.75,0.01,.1); assert(!settled(1.75)); // Pitch, not just yaw.
  sample(1.8,0.01,.1); assert(!settled(1.8));
  assert(!motion.settled(1.81,false,.3,.03,.1,.15));
  sample(1.9,0.01,.1); assert(!settled(1.9));
  sample(2.06,0.01,.1); assert(settled(2.06));
  motion.observe(2.1,2.1,"other",Eigen::Vector3d::Zero(),Eigen::Quaterniond::Identity(),.3);
  assert(!settled(2.1));            // Frame changes do not prove parking.
}
