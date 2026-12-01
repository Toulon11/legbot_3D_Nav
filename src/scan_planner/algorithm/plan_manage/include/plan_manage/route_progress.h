#pragma once
#include <Eigen/Core>
#include <algorithm>
#include <vector>
namespace scan_planner {
// Ordered route progress, not a global nearest-point jump across a wall/loop.
class RouteProgress {
 public:
  void reset(const std::vector<Eigen::Vector2d> &points) {
    points_=points;prefix_.assign(points.size(),0.);progress_=0.;have_pose_=false;
    for(size_t i=1;i<points.size();++i)prefix_[i]=prefix_[i-1]+(points[i]-points[i-1]).norm();
  }
  void observe(const Eigen::Vector2d &pose,double capture) {
    const double travelled=have_pose_?(pose-last_pose_).norm():0.;
    last_pose_=pose;have_pose_=true;
    if(points_.size()<2)return;
    const double end=std::min(prefix_.back(),progress_+capture+travelled);
    double best=1e100,best_progress=progress_;
    for(size_t i=1;i<points_.size();++i) {
      const double length=prefix_[i]-prefix_[i-1];
      if(length<1e-9 || prefix_[i]<progress_ || prefix_[i-1]>end)continue;
      const auto delta=points_[i]-points_[i-1];
      double fraction=(pose-points_[i-1]).dot(delta)/(length*length);
      fraction=std::clamp(fraction,std::max(0.,(progress_-prefix_[i-1])/length),std::min(1.,(end-prefix_[i-1])/length));
      const double error=(pose-(points_[i-1]+fraction*delta)).squaredNorm();
      if(error<best-1e-12) {best=error;best_progress=prefix_[i-1]+fraction*length;}
    }
    progress_=best_progress;
  }
  double remaining() const {return prefix_.empty()?0.:std::max(0.,prefix_.back()-progress_);}
 private:
  std::vector<Eigen::Vector2d> points_;
  std::vector<double> prefix_;
  double progress_=0.;bool have_pose_=false;
  Eigen::Vector2d last_pose_=Eigen::Vector2d::Zero();
};
}
