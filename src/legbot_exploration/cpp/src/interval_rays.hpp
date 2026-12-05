#pragma once
#include <array>
#include <algorithm>
#include <map>
#include <set>
#include <limits>
#include <cmath>
#include <cstdint>
#include <pybind11/numpy.h>
#include <pybind11/stl.h>

// Sorted indices downloaded from a bounded CUDA workspace. Only immutable
// per-frame evidence is compressed here, outside Python's per-voxel loops.
inline std::map<std::pair<int,int>,std::vector<std::pair<int,int>>> compress_free_voxels(
    pybind11::array_t<std::int64_t,pybind11::array::c_style|pybind11::array::forcecast> indices,
    std::array<int,3> low,std::array<int,3> shape,std::size_t max_voxels) {
  if(indices.ndim()!=1 || !max_voxels || shape[0]<1 || shape[1]<1 || shape[2]<1)
    throw std::invalid_argument("pct_invalid_ray_configuration");
  if(static_cast<std::size_t>(indices.size())>max_voxels)throw std::invalid_argument("pct_free_voxel_limit");
  std::int64_t size=1;
  for(int i=0;i<3;++i) {
    if(size>std::numeric_limits<std::int64_t>::max()/shape[i] ||
       static_cast<std::int64_t>(low[i])+shape[i]-1>std::numeric_limits<int>::max())
      throw std::invalid_argument("pct_ray_coordinate_limit");
    size*=shape[i];
  }
  auto values=indices.unchecked<1>();
  std::map<std::pair<int,int>,std::vector<std::pair<int,int>>> result;
  pybind11::gil_scoped_release release;
  std::int64_t previous=-1;
  auto column=result.end();
  for(pybind11::ssize_t i=0;i<indices.size();++i) {
    const auto id=values(i);
    if(id<=previous || id<0 || id>=size)throw std::invalid_argument("pct_invalid_ray_indices");
    previous=id;
    const auto xy=id/shape[2];
    const int z=low[2]+id%shape[2];
    const std::pair<int,int> key{low[0]+static_cast<int>(xy/shape[1]),low[1]+static_cast<int>(xy%shape[1])};
    // Linear indices are ordered by XY then Z. Look up/insert once per column,
    // not once for every free voxel downloaded from the device.
    if(column==result.end() || column->first!=key)
      column=result.emplace_hint(result.end(),key,std::vector<std::pair<int,int>>{});
    auto &spans=column->second;
    if(!spans.empty() && z==spans.back().second+1)spans.back().second=z;
    else spans.emplace_back(z,z);
  }
  return result;
}

// Free evidence is traced from an actual, timestamp-matched sensor origin.
// A range cap truncates evidence; it does not create an unobserved ceiling.
inline std::map<std::pair<int,int>,std::vector<std::pair<int,int>>> trace_free_columns(
    pybind11::array_t<float,pybind11::array::c_style|pybind11::array::forcecast> points,
    std::array<double,3> origin,double resolution,double ox,double oy,double oz,
    double max_range,std::size_t max_voxels) {
  if(points.ndim()!=2 || points.shape(1)!=3 || !std::isfinite(resolution) || resolution<=0 ||
     !std::isfinite(max_range) || max_range<=0 || !max_voxels)
    throw std::invalid_argument("pct_invalid_ray_configuration");
  const std::array<double,3> offset{ox-resolution*.5,oy-resolution*.5,oz};
  for(int i=0;i<3;++i) if(!std::isfinite(origin[i]) || !std::isfinite(offset[i]) ||
      std::abs((origin[i]-offset[i])/resolution)+max_range/resolution>
        std::numeric_limits<int>::max()-2.)
    throw std::invalid_argument("pct_ray_coordinate_limit");
  const auto input=points.unchecked<2>();
  std::map<std::pair<int,int>,std::set<int>> voxels;
  std::map<std::pair<int,int>,std::vector<std::pair<int,int>>> result;
  pybind11::gil_scoped_release release;
  std::size_t count=0;
  for(pybind11::ssize_t n=0;n<points.shape(0);++n) {
    std::array<double,3> delta{},direction{},crossing{},dt{};
    std::array<int,3> cell{},hit{},step{};
    bool finite=true;
    for(int i=0;i<3;++i) {
      const double value=input(n,i);
      finite &= std::isfinite(value) && std::abs((value-offset[i])/resolution)<
        std::numeric_limits<int>::max()-2.;
      delta[i]=value-origin[i];
    }
    if(!finite)continue;
    const double length=std::hypot(delta[0],delta[1],delta[2]);
    if(length<=1e-9)continue;
    const double reach=std::min(length,max_range);
    for(int i=0;i<3;++i) {
      direction[i]=delta[i]/length;
      cell[i]=static_cast<int>(std::floor((origin[i]-offset[i])/resolution));
      hit[i]=static_cast<int>(std::floor((input(n,i)-offset[i])/resolution));
      step[i]=direction[i]>0?1:direction[i]<0?-1:0;
      dt[i]=step[i]?resolution/std::abs(direction[i]):std::numeric_limits<double>::infinity();
      crossing[i]=step[i]?(offset[i]+(cell[i]+(step[i]>0))*resolution-origin[i])/direction[i]:dt[i];
    }
    double distance=0.;
    while(distance<reach-1e-9 && cell!=hit) {
      const double next=*std::min_element(crossing.begin(),crossing.end());
      if(std::min(next,reach)-distance>1e-9) {
        if(voxels[{cell[0],cell[1]}].insert(cell[2]).second && ++count>max_voxels)
          throw std::invalid_argument("pct_free_voxel_limit");
      }
      for(int i=0;i<3;++i) if(crossing[i]<=next+1e-10) {
        cell[i]+=step[i];crossing[i]+=dt[i];
      }
      distance=next;
    }
  }
  for(const auto &[xy,zs]:voxels) {
    auto &spans=result[xy];
    for(int z:zs) {
      if(!spans.empty() && z<=spans.back().second+1)spans.back().second=z;
      else spans.emplace_back(z,z);
    }
  }
  return result;
}
