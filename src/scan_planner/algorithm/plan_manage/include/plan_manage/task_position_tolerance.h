#pragma once
#include <scan_planner/msg/goal_request.hpp>
#include <std_msgs/msg/float64.hpp>
#include <cmath>
#include <limits>
#include <sstream>
#include <iomanip>
#include <string>

namespace scan_planner {
inline bool validTaskPositionTolerance(double value) {
  return std::isfinite(value) && value>=msg::GoalRequest::MIN_XY_TOLERANCE &&
      value<=msg::GoalRequest::MAX_XY_TOLERANCE;
}
// Legacy string actions retain their identity/geometry fields. The suffix is
// task metadata, never an independent executor configuration parameter.
inline double takeTaskPositionTolerance(std::string &payload,double inherited) {
  const std::string key="|xy_tolerance=";
  const auto at=payload.find(key);
  if(at==std::string::npos)return inherited;
  const auto text=payload.substr(at+key.size());payload.resize(at);
  try {std::size_t used=0;const double value=std::stod(text,&used);
    if(used==text.size() && validTaskPositionTolerance(value))return value;
  } catch(const std::exception&) {}
  return std::numeric_limits<double>::quiet_NaN();
}
inline std::string taskPositionToleranceSuffix(double value) {
  std::ostringstream out;out<<"|xy_tolerance="<<std::setprecision(17)<<value;return out.str();
}
}
