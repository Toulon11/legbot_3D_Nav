#pragma once
#include <optional>
#include <string_view>

namespace legbot_exploration {
// State publication and continuation scheduling share this policy. A caller
// must not arm a retry which report() immediately erases as an executing task.
inline std::optional<double> pct_selection_resume_at(std::string_view state,
    std::string_view detail,bool floor_selection,bool frontier_pending,double now,double delay) {
  const bool recovery_read=state=="local_recovery_waiting" &&
      (detail=="safe_destination_writer_busy" || detail=="safe_destination_uncommitted_version");
  const bool resume=state=="waiting_for_map_update" || recovery_read || state=="scan_escape_selecting" ||
      (state=="scan_escape_completed" && (detail=="global_map_stale" || detail=="global_map_read_busy")) ||
      (floor_selection && (state=="pct_local_search_pending" || state=="pct_floor_frontier_settled" ||
       state=="pct_floor_local_empty" || state=="pct_floor_complete" || state=="pct_floor_handoff_with_deferred_frontiers" ||
       (state=="cross_layer_waiting_for_forward_route" && frontier_pending)));
  return resume?std::optional<double>{now+delay}:std::nullopt;
}
}
