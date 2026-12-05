#include "legbot_exploration/ascent_task_lifecycle.hpp"
#include <cassert>
#include <string_view>
using namespace legbot_exploration;
int main() {
  assert(retire_platform_ascent("pct_upward_support",false,"platform_handoff"));
  assert(retire_platform_ascent("pct_floor_ascent_frontier",false,"platform_handoff"));
  assert(!retire_platform_ascent("pct_upward_support",true,"platform_handoff"));
  assert(!retire_platform_ascent("pct_return_home",true,"platform_handoff"));
  assert(!retire_platform_ascent("pct_frontier",false,"platform_handoff"));
  assert(!retire_platform_ascent("pct_upward_support",false,"planning_compute_budget"));
  assert(!retire_platform_ascent("pct_upward_support",false,"local_execution_wait"));
  assert(std::string_view(pct_target_role("pct_upward_support",true))=="upward_support");
  assert(std::string_view(pct_target_role("pct_frontier",true))=="pending_observation");
  assert(std::string_view(pct_target_role("pct_frontier",false))=="observation");
  assert(std::string_view(pct_target_role("pct_return_home",false))=="navigation_destination");
}
