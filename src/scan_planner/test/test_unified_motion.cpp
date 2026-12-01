#include <plan_manage/unified_motion.h>
#include <plan_manage/route_progress.h>
#include <cassert>
#include <random>
#include <iostream>
using scan_planner::UnifiedMotion;
int main() {
  scan_planner::RouteProgress route;
  route.reset({{0.,0.},{1.,0.},{1.,1.},{0.,1.},{0.,.01}});
  route.observe({0.,0.},.3);assert(route.remaining()>3.9);
  route.observe({.01,0.},.3);assert(route.remaining()>3.9);
  for(const auto &p:std::vector<Eigen::Vector2d>{{.5,0.},{1.,0.},{1.,.5},{1.,1.},{.5,1.},{0.,1.},{0.,.5},{0.,.01}})route.observe(p,.3);
  assert(route.remaining()<1e-8);
  UnifiedMotion m;
  const double dt=.01;
  std::mt19937 rng(42);std::uniform_real_distribution<double> random(-.5,.5);
  UnifiedMotion::State target{};
  for(int i=0;i<6000;++i) {
    if(i%67==0)target={random(rng),random(rng),2.*random(rng)};
    const auto v=m.velocity,a=m.acceleration;
    assert(m.step(target,dt));
    const double da=std::hypot(m.acceleration[0]-a[0],m.acceleration[1]-a[1]);
    assert(da<=m.limits.jerk*dt+1e-7);
    assert(std::abs(m.acceleration[2]-a[2])<=m.limits.yaw_jerk*dt+1e-7);
    assert(std::hypot(m.velocity[0],m.velocity[1])<=m.limits.speed+1e-7);
    assert(std::abs(m.velocity[1])<=m.limits.lateral+1e-7);
    assert(std::hypot(m.acceleration[0],m.acceleration[1])<=m.limits.acceleration+1e-7);
    assert(std::hypot(m.velocity[0]-v[0],m.velocity[1]-v[1])<=m.limits.acceleration*dt+1e-7);
  }
  UnifiedMotion::State displacement;double duration,travel;
  assert(m.stopForecast(m.velocity,m.acceleration,displacement,duration,&travel));
  assert(travel+1e-7>=std::hypot(displacement[0],displacement[1]));
  for(int i=0;i<600 && !m.stopped();++i)assert(m.step({},dt));
  assert(m.stopped());
  // Start from rest: a moving target reference must grow without a speed floor.
  m.reset();double first=0.;
  for(int i=0;i<150;++i) {assert(m.step({.2,0.,0.},dt));if(i==0)first=m.velocity[0];}
  assert(first>0. && first<.001);assert(m.velocity[0]>.19);
  std::cout<<"PASS randomized retarget/stop continuity, vector acceleration and jerk, no minimum-speed jump\n";
}
