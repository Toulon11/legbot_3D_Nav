#include <plan_manage/reference_timing.h>
#include <cassert>
#include <chrono>
#include <iostream>

using Eigen::Vector3d;
using ego_planner::timedReference;
int main() {
  const Vector3d zero=Vector3d::Zero();
  std::cout<<"length,points,duration,peak_speed,peak_acceleration,jerk_bound,iterations,compute_ms\n";
  for(double length:{.08,3.,10.,20.}) {
    double expected=-1.;
    for(int count:{2,3,21,101}) {
      std::vector<Vector3d> points;
      for(int i=0;i<count;++i)points.emplace_back(length*i/(count-1),0.,.32);
      const auto began=std::chrono::steady_clock::now();
      auto timed=timedReference(points,zero,zero,zero,zero,1.,.5,2.);
      const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-began).count();
      assert(timed.speed_bound<=1.000001 && timed.acceleration_bound<=.500001 && timed.jerk_bound<=2.000001);
      if(expected<0.)expected=timed.duration;
      assert(std::abs(expected-timed.duration)<1e-6);
      auto &p=timed.trajectory;
      assert((p.evaluate(0.)-points.front()).norm()<1e-7);
      assert((p.evaluate(timed.duration)-points.back()).norm()<1e-7);
      assert(p.evaluateVel(0.).norm()<1e-7 && p.evaluateVel(timed.duration).norm()<1e-7);
      assert(p.evaluateAcc(0.).norm()<1e-7 && p.evaluateAcc(timed.duration).norm()<1e-7);
      double peak=0.,acc=0.;
      for(int k=0;k<=4000;++k) {
        const double t=timed.duration*k/4000.;
        auto point=p.evaluate(t);
        assert(point.allFinite() && point.x()>=-1e-7 && point.x()<=length+1e-7);
        assert(std::abs(point.y())<1e-7 && std::abs(point.z()-.32)<1e-7);
        peak=std::max(peak,p.evaluateVel(t).norm());acc=std::max(acc,p.evaluateAcc(t).norm());
      }
      if(length>=10.)assert(peak>.9 && timed.duration<length/0.8+3.);
      std::cout<<length<<','<<count<<','<<timed.duration<<','<<peak<<','<<acc<<','<<timed.jerk_bound<<','<<timed.iterations<<','<<ms<<'\n';
    }
  }
  // Corners and stair heights remain mandatory fit points. Every segment is
  // continuously bounded; zero endpoint states and C2 joins are retained.
  for(auto points:{std::vector<Vector3d>{{0,0,.32},{3,0,.32},{3,3,.32},{6,3,.32}},
      std::vector<Vector3d>{{0,0,.32},{.2,0,.47},{.4,0,.62},{.6,0,.77},{1.5,0,.77}}}) {
    auto timed=timedReference(points,zero,zero,zero,zero,1.,.5,2.);
    double at=0.;std::vector<Vector3d> knots{timed.trajectory.evaluate(0.)};
    for(double dt:timed.trajectory.getTimes()) {
      at+=dt;knots.push_back(timed.trajectory.evaluate(at));
      if(at<timed.duration-1e-5) {
        assert((timed.trajectory.evaluateVel(at-1e-6)-timed.trajectory.evaluateVel(at+1e-6)).norm()<1e-4);
        assert((timed.trajectory.evaluateAcc(at-1e-6)-timed.trajectory.evaluateAcc(at+1e-6)).norm()<1e-4);
      }
    }
    for(const auto &point:points)assert(std::any_of(knots.begin(),knots.end(),[&](const Vector3d &q){return (point-q).norm()<1e-7;}));
  }
  auto moving=timedReference({{0,0,.32},{10,0,.32}},Vector3d(.4,0,0),Vector3d(.2,0,0),Vector3d(.1,0,0),zero,1.,.5,2.);
  assert((moving.trajectory.evaluateVel(0.)-Vector3d(.4,0,0)).norm()<1e-7);
  assert((moving.trajectory.evaluateAcc(0.)-Vector3d(.1,0,0)).norm()<1e-7);
  bool rejected=false;
  try{timedReference({{0,0,0},{.01,0,0}},Vector3d(1,0,0),zero,zero,zero,1.,.5,2.);}catch(const std::invalid_argument&){rejected=true;}
  assert(rejected);
}
