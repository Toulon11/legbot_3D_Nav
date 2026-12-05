#pragma once
#include <string_view>
namespace legbot_exploration {
inline bool automatic_ascent(std::string_view policy,bool required=false) {
  return !required && (policy=="pct_upward_support" || policy=="pct_floor_ascent_frontier");
}
inline bool retire_platform_ascent(std::string_view policy,bool required,std::string_view wait_reason) {
  return automatic_ascent(policy,required) && wait_reason=="platform_handoff";
}
inline const char *pct_target_role(std::string_view policy,bool partial) {
  if(policy=="pct_frontier_approach")return partial?"frontier_approach_advance":"frontier_approach_hint";
  if(policy=="pct_upward_support")return "upward_support";
  if(policy=="pct_return_home")return "navigation_destination";
  return partial?"pending_observation":"observation";
}
}
