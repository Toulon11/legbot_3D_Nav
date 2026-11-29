#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace scan_planner {
// Ordered arc progress, not intermediate arrival/stop requests. Restrict the
// projection window so a loop's nearby endpoint cannot complete the mission
// or attract the local planning horizon before its earlier legs are traversed.
class ReferenceProgress {
 public:
  using Point=std::array<double,3>;
  void reset(const Point &start,const std::vector<Point> &reference={}) {
    points_={start};arc_={0.};progress_=0.;previous_=start;
    for(const auto &p:reference) {
      const double d=distance(points_.back(),p);
      if(d>1e-6){points_.push_back(p);arc_.push_back(arc_.back()+d);}
    }
  }
  void update(const Point &position) {
    if(points_.size()<2){previous_=position;return;}
    const double limit=std::min(arc_.back(),progress_+std::max(.5,2.*distance(position,previous_)));
    previous_=position;
    double best=1e100,next=progress_;
    for(std::size_t i=1;i<points_.size();++i) {
      if(arc_[i]<progress_-1e-6)continue;
      if(arc_[i-1]>limit)break;
      const double length=arc_[i]-arc_[i-1];
      double dot=0.;for(int j=0;j<3;++j)dot+=(position[j]-points_[i-1][j])*(points_[i][j]-points_[i-1][j]);
      const double low=std::max(0.,(progress_-arc_[i-1])/length);
      const double high=std::min(1.,(limit-arc_[i-1])/length);
      if(high<low)continue;
      const double t=std::clamp(dot/(length*length),low,high);
      Point projected{};for(int j=0;j<3;++j)projected[j]=points_[i-1][j]+t*(points_[i][j]-points_[i-1][j]);
      const double d=distance(projected,position);
      if(d<best-1e-9){best=d;next=arc_[i-1]+t*length;}
    }
    progress_=std::max(progress_,next);
  }
  bool atEnd(double tolerance) const {
    return points_.size()<2 || arc_.back()-progress_<=std::max(.1,tolerance+.05);
  }
  double fraction() const {return points_.size()<2?1.:progress_/arc_.back();}
  double remaining() const {return points_.size()<2?0.:std::max(0.,arc_.back()-progress_);}
 private:
  static double distance(const Point &a,const Point &b) {
    return std::sqrt((a[0]-b[0])*(a[0]-b[0])+(a[1]-b[1])*(a[1]-b[1])+(a[2]-b[2])*(a[2]-b[2]));
  }
  std::vector<Point> points_;
  std::vector<double> arc_;
  Point previous_{};
  double progress_=0.;
};
}
