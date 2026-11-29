#include <plan_manage/terminal_approach.h>
#include <plan_manage/reference_progress.h>
#include <cassert>
#include <iostream>

int main() {
  using namespace scan_planner;
  assert(terminalSpeed(0.,.5,.3,4.,.1)==0.);
  double previous=0.;
  for(int i=1;i<=200;++i) {
    const double d=i*.005,v=terminalSpeed(d,.5,.3,4.,.1);
    assert(v>=previous && v<=.5);
    assert(brakingDistance(v,.3,4.,.1)<=d+1e-8);
    previous=v;
  }
  assert(terminalSpeed(.15,.5,.3,4.,.2)<terminalSpeed(.15,.5,.3,4.,.1));
  // A loop's nearby endpoint cannot trigger braking at its start.
  ReferenceProgress route;
  route.reset({0.,0.,0.},{{1.,0.,0.},{1.,1.,0.},{0.,1.,0.},{.05,0.,0.}});
  route.update({0.,0.,0.});
  assert(route.remaining()>3.);
  assert(terminalSpeed(route.remaining(),.5,.3,4.,.1)>.499);
  CommandSmoother command;
  Eigen::Vector2d previous_acc=command.acceleration;
  for(int i=0;i<900;++i) {
    const Eigen::Vector2d target=i<250?Eigen::Vector2d(.4,0.):
        i<450?Eigen::Vector2d(0.,.2):Eigen::Vector2d::Zero();
    const auto velocity=command.step(target,.3,4.,.01);
    assert(velocity.allFinite());
    assert(command.acceleration.norm()<=.300001);
    assert((command.acceleration-previous_acc).norm()<=.040001);
    previous_acc=command.acceleration;
  }
  assert(command.velocity.norm()<1e-6);
  assert(command.acceleration.norm()<1e-6);
  // Low calculated commands stay low; this is not a minimum speed floor.
  for(int i=0;i<250;++i)command.step({.02,0.},.3,4.,.01);
  assert(std::abs(command.velocity.x()-.02)<.001);
  std::cout<<"PASS braking profile, ordered loop distance, command acceleration/jerk and zero-speed settling\n";
}
