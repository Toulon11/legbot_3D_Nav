#pragma once
#include "legbot_exploration/single_floor_exploration.hpp"
#include <memory>
#include <map>
#include <optional>
#include <string>
#include <vector>
#include <functional>

namespace legbot_exploration {
struct LayerPoint { double x=0, y=0, z=0; };
struct PctUnknownBlocker {
  Point point;  // Estimated ground XYZ for observation only.
  int slice;
  std::uint64_t version;
};
struct FloorViewLimits {
  double xy_tolerance, first_budget, review_budget, review_slice;
  int max_attempts=2;
  double max_step=0., min_rise=0.;
  std::optional<double> review_remaining;
};
struct PctInspectionSnapshot;
// Publication-only native buffers. Apply every delta in order; a full view is
// assembled outside the planning-map lock, without Python or a second map.
class PctInspectionCache {
 public:
  PctInspectionCache();
  ~PctInspectionCache();
  std::shared_ptr<const PctInspectionSnapshot> apply(const PctInspectionSnapshot &,bool full);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
struct PctInspection {
  // Wire payloads only; immutable export snapshots are not planning maps.
  std::vector<std::uint8_t> surfaces,display,returns,ceilings;
  std::vector<Point> preview_nodes,preview_candidates,path;
  std::string preview_state="disabled",metadata="{}";
  bool valid=false;
};
struct PctFrontier {
  std::uint64_t id=0,revision=0;
  Point frontier{};  // Unknown-boundary reference height; observers use measured ground XYZ.
  Cell cell{};
  double gain=0.0,observer_ms=0.0;
  std::vector<double> observation_gains; // Visible physical cells per stance.
  std::size_t cells=0;
  int attempt=0;
  bool direction_limited=false;
  bool band_search=false;
  bool route_band_single_pose=false; // Controller-only proposal; do not append other stances while planning it.
  std::vector<std::array<double,2>> observation_band_scores; // Section rank, XY distance to its boundary center.
  std::vector<Point> observations, display;
  std::vector<double> observation_yaws;
  std::string floor_failure;
  std::optional<Point> first_rejected;
  std::vector<PctUnknownBlocker> unknown_blockers;
};
struct PctFrontiers {
  struct SupportView {
    Point ground;
    double yaw;
    std::uint64_t evidence=0;
  };
  bool valid=false;
  std::uint64_t version=0, geometry_version=0;
  std::size_t frontier_cells=0,known_surface_cells=0,safe_cells=0,no_observation_clusters=0;
  std::size_t unreachable_observers=0;
  std::size_t scoped_frontier_cells=0;
  std::size_t deferred_floor_frontier_cells=0;
  std::size_t disconnected_floor_frontier_cells=0;
  std::size_t pending_review_clusters=0;
  std::size_t deferred_review_clusters=0,missing_connection_clusters=0;
  bool reviewing=false;
  bool fast_floor=false;
  std::size_t fast_skipped_clusters=0,fast_skipped_cells=0;
  std::size_t small_skipped_clusters=0,small_skipped_cells=0;
  std::size_t low_yield_deferred_clusters=0,low_yield_deferred_cells=0;
  std::size_t global_first_after_local_failure_clusters=0,global_first_after_local_failure_cells=0;
  std::vector<PctUnknownBlocker> unknown_blockers;
  std::string scope="global";
  Point window_center{};
  double query_ms=0.;
  bool query_pending=false;
  bool observer_bounds_valid=false;
  std::optional<double> pending_observer_lower_bound;
  std::size_t unresolved_observer_clusters=0;
  std::vector<std::uint64_t> deferred_observer_clusters;
  std::map<std::uint64_t,std::size_t> observer_work;
  std::string observer_progress="[]";
  bool support_query_pending=false;
  bool support_progress_only=false;
  std::optional<XY> platform_floor;
  std::size_t query_checked_clusters=0;
  double observer_prepare_ms=0.,observer_geometry_ms=0.,observer_visibility_ms=0.;
  bool observer_batch_prepared=false;
  std::size_t observer_batch_poses=0,observer_batch_pairs=0;
  double observer_batch_ms=0.;
  std::map<std::string,double> observer_phase_ms;
  double extraction_ms=0.0;
  std::vector<PctFrontier> clusters;
  std::vector<std::uint64_t> no_view_clusters, observer_timeout_clusters;
  std::vector<SupportView> upward_support_targets;
  std::string error, metadata="{}";
};
struct PctResult {
  std::string reason, metadata = "{}";
  std::vector<Point> points;
  std::vector<PctUnknownBlocker> unknown_blockers;
  std::optional<bool> start_safe, goal_safe;
  std::optional<double> start_ground_z;
  enum class Outcome { complete,partial,blocked,retry,invalid_start,start_recovery };
  Outcome outcome=Outcome::blocked;
  Point request_start{},final_target{};
  std::uint64_t map_version=0;
};
struct PctNavigationOptions {
  std::optional<XY> floor;
  std::optional<double> budget,minimum_stop_ground,heading;
  double xy_tolerance=.15;
  bool require_observation=false;
  bool allow_partial=true; // Only the selected target navigator may execute prefixes.
  std::vector<Point> startup_contacts; // Stable current contacts; startup-only local SCAN recovery.
  // Pure synchronous predicates. Never retained by Python or cached routes.
  std::function<bool(const Point &)> stop_validator,partial_stop_validator;
};
struct PctReferencePreparationOptions {
  double spacing=.5,corner_degrees=20.,obstacle_margin=.2,budget_ms=50.;
};
struct PctReferenceGeometryOptions {
  double preferred_clearance=.15,max_offset=.20,budget_ms=50.;
  int iterations=8;
};
struct PctObservation {
  bool ready=false, fresh=false;
  std::vector<std::uint64_t> reopened_clusters;
  std::optional<std::uint64_t> evidence;
  double yaw=0.;
  std::optional<double> side_yaw;
  std::optional<Point> region;
  std::optional<std::array<double,2>> band_score;
  std::size_t gain=0;
  std::size_t resolved_frontier_cells=0;
  std::string reason, floor_attempt, metadata="{}";
  std::vector<PctUnknownBlocker> unknown_blockers;
};
struct PctPointCheck {
  bool ready=false, physical_conflict=false;
  std::string reason, metadata="{}";
  std::optional<double> ground_z, platform_height;
};
struct PctObservationPose {
  enum class Motion { stationary, shift, reverse };
  Point gap, stance;
  double yaw;
  Motion motion;
};
// The map owner serializes append with plan/read operations using SharedLayerMap.
// Only the current frame is exposed to Python; cumulative storage is sparse height evidence.
class PctBackend {
 public:
  PctBackend(std::string root, double reference_height,
             std::size_t max_surface_records, std::size_t max_cells, std::string settings_json="{}");
  ~PctBackend();
  void append(const std::vector<LayerPoint> &points,std::optional<Point> sensor_origin=std::nullopt,
              std::optional<double> body_height=std::nullopt,
              const std::vector<LayerPoint> &free_ray_endpoints={},
              std::optional<double> frontier_query_height=std::nullopt);
  bool refresh(std::uint64_t version);
  PctInspection inspect(std::uint64_t version,const Point &base,bool display,
                        std::size_t max_display,bool preview,double radius,
                        double min_gain,std::size_t max_candidates,std::size_t max_nodes);
  // Capture only immutable changed chunks under SharedLayerMap::mutex.
  // Rendering never touches Python, the backend, or the live map.
  // defer_full also defers reset/full buffer lists: consume that delta through
  // PctInspectionCache outside the map lock before rendering it.
  std::shared_ptr<const PctInspectionSnapshot> capture_inspection(std::uint64_t version,bool full=true,
                                                               bool defer_full=false);
  static PctInspection render_inspection(const PctInspectionSnapshot &,std::size_t max_display,
                                        bool full,std::string *coverage_update=nullptr,
                                        bool coverage_full=false);
  // Legacy source compatibility only; forwards to navigate, all modes alike.
  PctResult plan(std::uint64_t version, const Point &start, const Point &target,
      bool explicit_surface=false, std::optional<XY> floor=std::nullopt,
      bool collect_blockers=false,bool stair_segment=false,std::optional<double> budget=std::nullopt,
      bool allow_partial=false,bool approach_only=false,
      std::optional<double> minimum_stop_ground=std::nullopt);
  PctResult navigate(std::uint64_t version,const Point &start,const Point &target,
                     const PctNavigationOptions &options={});
  bool commit_progress(std::uint64_t version,const Point &target,const Point &endpoint,
                       std::optional<XY> floor=std::nullopt);
  bool route_ready(std::uint64_t version,const Point &start,const std::vector<Point> &path,
                   std::optional<XY> floor=std::nullopt,double tolerance=.15);
  PctResult plan_shift(std::uint64_t version,const Point &start,const Point &target);
  // Read-only terrain certificate, no start_ready gate and no A* search.
  PctResult escape_terrain_corridor(std::uint64_t version,const Point &start,const Point &target);
  PctResult plan_stair_reverse(std::uint64_t version,const Point &start,const Point &target);
  // Body XYZ and roll/pitch/yaw in; surface XYZ targets in. A fixed stance
  // and zero minimum gain admit navigation only, never bypass arrival safety.
  // current_observation admits only the actual stationary stance with positive
  // visible gain; its body support remains mandatory, its outer disc may be unknown.
  std::vector<PctObservationPose> observation_poses(std::uint64_t version,const Point &base,
      const Point &attitude,const std::vector<Point> &targets,std::optional<bool> include_moves=std::nullopt,
      std::optional<double> ascent=std::nullopt,std::optional<XY> floor=std::nullopt,
      std::optional<Point> stance=std::nullopt,double tolerance=.15,int minimum_gain=1,
      bool current_observation=false,bool navigation_candidates=false,bool *pending=nullptr,
      std::string *diagnostics=nullptr);
  PctFrontiers frontiers(std::uint64_t version,const Point &base=Point{},double minimum_distance=0.0,
                        std::optional<Point> window=std::nullopt,double query_budget=0.,
                        std::optional<Point> continuation=std::nullopt,
                        std::optional<XY> floor=std::nullopt,bool geometry_only=false,
                        std::optional<XY> platform_floor=std::nullopt,
                        std::optional<FloorViewLimits> floor_selection=std::nullopt,
                        std::optional<double> stair_heading=std::nullopt,bool seek_ascent=false,
                        const std::vector<std::uint64_t> &excluded_clusters={},bool nearby_review=false,
                        bool connected_platform=false);
  bool complete_observation(std::uint64_t version,const PctFrontier &frontier,const Point &point);
  bool refresh_frontier_displays(std::uint64_t version,std::vector<PctFrontier> &clusters);
  std::vector<Point> recovery_targets(std::uint64_t version, const Point &start);
  std::vector<Point> stair_review_points(std::uint64_t version,const Point &base,double heading);
  PctPointCheck point_check(std::uint64_t version, const Point &point,bool platform=false,
                            std::optional<XY> departure_floor=std::nullopt,double landing_heading=0.,
                            bool landing_recovery=false,std::optional<XY> floor=std::nullopt,
                            bool tread_support=false,std::optional<double> platform_reference=std::nullopt,
                            bool descending_landing=false);
  PctObservation observation_task(std::uint64_t version,const std::string &operation,
      std::uint64_t cluster,const Point &point,double yaw=0.,double half_angle=0.,
      const std::vector<PctUnknownBlocker> *blockers=nullptr);
  PctObservation arrival_area(std::uint64_t version,const Point &target,double xy_tolerance,double heading);
  bool start_ready(std::uint64_t version, const Point &start,std::optional<XY> floor=std::nullopt);
  std::optional<std::uint64_t> recovery_evidence(
      std::uint64_t version,const Point &base,std::optional<Point> forward=std::nullopt);
  std::vector<Point> prepare_reference(std::uint64_t version,const Point &start,
      const std::vector<Point> &path,std::optional<XY> floor,
      const PctReferencePreparationOptions &,std::string *metadata=nullptr);
  std::vector<Point> optimize_reference(std::uint64_t version,const Point &start,
      const std::vector<Point> &path,std::optional<XY> floor,
      const PctReferenceGeometryOptions &,std::string *metadata=nullptr);
  std::size_t point_count() const;
  const std::string &last_error() const;
  const std::string &map_metadata() const;
  bool committed_floor_task_resolved(std::uint64_t cluster) const;
 private:
  PctResult plan_with_method(const char *method,std::uint64_t version,const Point &start,
                             const Point &target,std::optional<XY> floor=std::nullopt,
                             std::optional<double> budget=std::nullopt,
                             std::optional<double> minimum_stop_ground=std::nullopt,
                             const PctNavigationOptions *navigation=nullptr);
  std::vector<Point> read_points(const char *method,std::uint64_t version,const Point &base,
      std::optional<double> heading=std::nullopt);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace legbot_exploration
