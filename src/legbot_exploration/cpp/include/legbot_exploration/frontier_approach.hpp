#pragma once
#include "legbot_exploration/pct_backend.hpp"
#include <cmath>
#include <optional>
#include <string_view>

namespace legbot_exploration {
inline bool terminal_partial_frontier_failure(std::string_view reason) {
  return reason=="pct_partial_goal_known_obstacle" || reason=="pct_partial_known_barrier" ||
      reason=="pct_partial_without_unknown_evidence" || reason=="pct_partial_unknown_gap_insufficient";
}
inline bool ordinary_frontier_policy(std::string_view policy) {
  return policy=="pct_frontier" || policy=="pct_frontier_fast" ||
      policy=="pct_frontier_review" || policy=="pct_frontier_approach" ||
      policy=="pct_platform_observation";
}
}
