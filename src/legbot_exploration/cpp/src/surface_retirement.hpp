#pragma once
#include <pybind11/numpy.h>
#include <array>
#include <vector>
#include <cmath>
#include <cstdint>

// Small, bounded conflict batches. This operates on immutable current rays;
// it never borrows accumulated free voxels or removes any mapping record.
inline std::vector<std::uint16_t> surface_free_masks(
    pybind11::array_t<float,pybind11::array::c_style|pybind11::array::forcecast> points,
    std::array<double,3> origin,const std::vector<std::array<double,3>> &surfaces,
    double resolution,double ox,double oy,double range,double margin) {
  if(points.ndim()!=2 || points.shape(1)!=3 || resolution<=0 || range<=0 || margin<0)
    throw std::invalid_argument("pct_invalid_surface_retirement_input");
  auto input=points.unchecked<2>();
  std::vector<std::uint16_t> masks(surfaces.size(),0);
  pybind11::gil_scoped_release release;
  for(std::size_t i=0;i<surfaces.size();++i) {
    const auto &surface=surfaces[i];
    const double cx=ox+surface[0]*resolution,cy=oy+surface[1]*resolution;
    for(pybind11::ssize_t n=0;n<points.shape(0) && masks[i]!=65535;++n) {
      const double dx=input(n,0)-origin[0],dy=input(n,1)-origin[1],dz=input(n,2)-origin[2];
      if(!std::isfinite(dx+dy+dz) || std::abs(dz)<1e-12)continue;
      const double t=(surface[2]-origin[2])/dz;
      if(t<=0 || t>=1)continue;
      const double distance=std::hypot(dx,dy,dz);
      if(t*distance>=range-margin || (1-t)*distance<=margin)continue;
      const double x=(origin[0]+t*dx-cx)/resolution+.5;
      const double y=(origin[1]+t*dy-cy)/resolution+.5;
      if(x<=1e-9 || y<=1e-9 || x>=1-1e-9 || y>=1-1e-9)continue;
      masks[i] |= std::uint16_t(1u<<(static_cast<int>(std::floor(x*4))+
                                           4*static_cast<int>(std::floor(y*4))));
    }
  }
  return masks;
}
