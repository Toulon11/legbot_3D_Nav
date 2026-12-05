#pragma once
#include <array>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace legbot_exploration {
// Preserve the PCT polyline. Only adjacent numerical duplicates are removed;
// no distance thinning, angle threshold, height adjustment or curve fitting.
// The exact terminal point is retained even when it replaces a near duplicate.
inline std::vector<std::array<double,3>> prepare_reference_path(
    const std::vector<std::array<double,3>> &raw,double duplicate_epsilon) {
  if(!std::isfinite(duplicate_epsilon) || duplicate_epsilon<0. || duplicate_epsilon>.01)
    throw std::invalid_argument("reference_duplicate_epsilon must be in [0, 0.01] metres");
  std::vector<std::array<double,3>> result;result.reserve(raw.size());
  for(std::size_t i=0;i<raw.size();++i) {
    const auto &p=raw[i];
    if(!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2]))
      throw std::invalid_argument("non-finite PCT reference point");
    const bool duplicate=!result.empty() &&
        std::hypot(p[0]-result.back()[0],p[1]-result.back()[1],p[2]-result.back()[2])<=duplicate_epsilon;
    if(!duplicate)result.push_back(p);
    else if(i+1==raw.size())result.back()=p;
  }
  return result;
}
}
