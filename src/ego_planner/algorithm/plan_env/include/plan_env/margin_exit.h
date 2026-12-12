#pragma once
#include <plan_env/body_collision.h>
#include <vector>
#include <limits>

namespace ego_planner {
// Exact XY segment/AABB distance: split at all slab crossings, then minimize
// each (piecewise quadratic) squared distance. No centreline-only sampling.
inline double segmentVoxelDistance(const Eigen::Vector3d &a,const Eigen::Vector3d &b,
                                  const Eigen::Vector3d &centre,double resolution) {
  const Eigen::Vector2d delta=(b-a).head<2>();
  std::vector<double> cuts{0.,1.};
  for(int axis=0;axis<2;++axis)if(std::abs(delta[axis])>1e-12)
    for(double side:{-.5,.5}) {
      const double t=(centre[axis]+side*resolution-a[axis])/delta[axis];
      if(t>0. && t<1.)cuts.push_back(t);
    }
  std::sort(cuts.begin(),cuts.end());double best=std::numeric_limits<double>::infinity();
  const auto distance=[&](double t){Eigen::Vector3d gradient;return voxelDistanceXY(a+(b-a)*t,centre,resolution,gradient);};
  for(size_t i=1;i<cuts.size();++i) {
    const double lo=cuts[i-1],hi=cuts[i],mid=(lo+hi)*.5;
    Eigen::Vector2d offset=Eigen::Vector2d::Zero(),slope=Eigen::Vector2d::Zero();
    for(int axis=0;axis<2;++axis) {
      const double value=a[axis]+delta[axis]*mid;
      const double lower=centre[axis]-resolution*.5,upper=centre[axis]+resolution*.5;
      if(value<lower){offset[axis]=a[axis]-lower;slope[axis]=delta[axis];}
      if(value>upper){offset[axis]=a[axis]-upper;slope[axis]=delta[axis];}
    }
    best=std::min({best,distance(lo),distance(hi),distance(slope.squaredNorm()>1e-20?
        std::clamp(-offset.dot(slope)/slope.squaredNorm(),lo,hi):lo)});
  }
  return best;
}

// Only the existing SAFETY MARGIN may overlap at the start. The physical
// radius stays collision-free throughout. Existing overlap must decrease;
// no new margin overlap is permitted. Normal planning always uses full margin.
inline bool marginExitVoxel(const Eigen::Vector3d &origin,const Eigen::Vector3d &target,
                           const Eigen::Vector3d &voxel,double resolution,
                           double physical_radius,double margin,bool final) {
  Eigen::Vector3d gradient;
  const double initial=voxelDistanceXY(origin,voxel,resolution,gradient),padded=physical_radius+margin;
  const double closest=segmentVoxelDistance(origin,target,voxel,resolution);
  if(closest<=physical_radius+1e-6)return false;
  if(initial>padded+1e-6)return closest>padded+1e-6;
  // Convex distance to a box is nondecreasing along a ray iff its initial
  // directional derivative is nonnegative (origin is physically outside).
  if(gradient.dot(target-origin)<-1e-9)return false;
  return !final || voxelDistanceXY(target,voxel,resolution,gradient)>padded+1e-6;
}
} // namespace ego_planner
