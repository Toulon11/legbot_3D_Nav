#include "exploration_controller.hpp"
#include "exploration_controller_util.hpp"
#include "legbot_exploration/ascent_task_lifecycle.hpp"
#include "legbot_exploration/reference_path.hpp"
#include "legbot_exploration/frontier_approach.hpp"

namespace legbot_exploration {

bool ExplorationController::try_dispatch_route() {
  if(active_ || !path_processor_.active())return false;
  if(!base_ || wall_now()-base_wall_>options_.odom_timeout_ || options_.observation_only_ || paused_ ||
     !ready_ || output_.waypoint_subscribers()==0)return false;
  if(path_processor_.source()=="recovery_scan_direct") {
    if(!recovery_.blocker_recovery_ || !recovery_.blocker_recovery_->action ||
       !stable_four_foot_support(wall_now()))return false;
    const auto &origin=recovery_.blocker_recovery_->motion_start;
    if(std::hypot((*base_)[0]-origin[0],(*base_)[1]-origin[1])>.05 ||
       std::abs((*base_)[2]-origin[2])>.05)return false;
  }
  // Task completion/relabeling never truncates an accepted movement route.
  // Physical safety remains enforced by SCAN and the execution controller.
  publish_target(path_processor_.current(),path_processor_.recovery()?"recovery_route":
                 path_processor_.source()+"_route");
  return active_.has_value();
}

void ExplorationController::publish_target(const XY &xy, const std::string &detail) {
  if(active_ || !base_)return;
  // A latched plan_ready from the preceding waypoint must not arm this one.
  pending_scan_failure_.reset();
  pending_scan_ack_.reset();
  path_processor_.begin_execution();
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = clock_->now();
  const auto dispatch=path_processor_.dispatch(stamp_ns(msg.header.stamp),*base_);
  if(!dispatch) {report("execution_dispatch_unavailable");return;}
  msg.header.frame_id = options_.frame_id_;
  msg.pose.position.x = xy[0];
  msg.pose.position.y = xy[1];
  // The exploration launch enables SCAN message-Z. Preserve PCT XYZ;
  // occupancy/recovery XY routes use the measured current base height.
  msg.pose.position.z = path_processor_.current_z().value_or((*base_)[2]);
  msg.pose.orientation.w = 1.0;
  active_ = Active{};
  active_->xy = xy;
  active_->input_stamp = stamp_ns(msg.header.stamp);
  active_->pose_at_send = *base_;
  active_->trajectory_start_index = trajectory_.poses.size();
  active_->map_version_at_send = map_.version();
  active_->layer_version_at_send = layer_version_;
  active_->goal_id = path_processor_.goal_id();
  active_->attempt_id = path_processor_.attempt_id();
  active_->stage_index = path_processor_.index();
  active_->source_at_send = path_processor_.source();
  active_->reference_route = path_processor_.waypoints();
  active_->reference_point_count = dispatch->reference_points.size();
  const XY here{(*base_)[0], (*base_)[1]};
  active_->raw_distance_at_send = nearest_obstacle_distance(
      here, raw_obstacles_, raw_occupancy_wall_);
  active_->inflated_distance_at_send = nearest_obstacle_distance(
      here, external_obstacles_, occupancy_wall_);
  active_->recovery = control_mode_ == ExplorationMode::recovery;
  active_->observed_cells_at_send = selected_pct_?0:map_.project({(*base_)[0], (*base_)[1]}).size();
  active_scan_bspline_.reset();
  if(dispatch->request==RecoveryRequest::turn || dispatch->request==RecoveryRequest::reverse ||
     dispatch->request==RecoveryRequest::shift) {
    active_->stamp=active_->input_stamp;
    active_->turn=dispatch->request==RecoveryRequest::turn;
    active_->reverse=!active_->turn;
    path_processor_.bind_scan_goal(*active_->stamp);
    std_msgs::msg::String action;action.data=dispatch->action_payload;
    if(active_->turn) output_.recovery_turn(action);
    else {
      if(path_processor_.source()=="recovery_scan_escape") {
        if(!output_.recovery_escape) {active_.reset();return;}
        output_.recovery_escape(action);
      } else output_.recovery_reverse(action);
    }
  } else {
    scan_planner::msg::GoalRequest request;
    request.target=msg;request.goal_id=active_->goal_id;request.attempt_id=active_->attempt_id;
    request.waypoint_index=static_cast<std::uint32_t>(active_->stage_index);
    request.has_xy_tolerance=dispatch->xy_tolerance.has_value();
    request.xy_tolerance=dispatch->xy_tolerance.value_or(0.0);
    request.preprocess_reference=options_.local_reference_preprocessing_;
    for(const auto &p:dispatch->reference_points) {
      geometry_msgs::msg::Point point;point.x=p[0];point.y=p[1];point.z=p[2];
      request.reference_points.push_back(point);
    }
    if(path_processor_.source()=="recovery_local_goal") {
      active_->identified_request=true;bind_scan_goal(active_->input_stamp);
      request.reference_points.clear();output_.recovery_goal(request);
    } else output_.waypoint(request);
  }
  if(route_stage_reached_wall_) {
    RCLCPP_INFO(logger_,"Route handoff goal=%llu stage=%zu handoff_ms=%.3f",
        static_cast<unsigned long long>(active_->goal_id),active_->stage_index,
        1000.*(wall_now()-*route_stage_reached_wall_));
    route_stage_reached_wall_.reset();
  }
  publish_goal_diagnostic(*active_, "sent", "");
  report("goal_sent", detail);
}

void ExplorationController::publish_planned_path(const PlannedRoute &route,const std::vector<Point> *reference_xyz) {
  nav_msgs::msg::Path path;
  path.header.frame_id = options_.frame_id_;
  path.header.stamp = clock_->now();
  std::size_t point_index=0;
  for (const auto &xy : route.points) {
    geometry_msgs::msg::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = xy[0];
    pose.pose.position.y = xy[1];
    const auto &xyz=reference_xyz?*reference_xyz:path_processor_.xyz();
    pose.pose.position.z = xyz.size()==route.points.size() ?
        xyz[point_index][2] : (base_ ? (*base_)[2] : 0.0);
    ++point_index;
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  output_.planned_path(path);
  // Candidate paths have separate diagnostic topics. These three topics
  // show only the route that the path processor actually selected.
  nav_msgs::msg::Path empty;
  empty.header = path.header;
  const auto &source = path_processor_.source();
  const bool has_route = !path.poses.empty();
  output_.selected_occupancy_path(
      has_route && source == "occupancy" ? path : empty);
  output_.selected_layer_path(
      has_route && source == "layer" ? path : empty);
  output_.selected_recovery_path(
      has_route && source.rfind("recovery", 0) == 0 ? path : empty);
}

void ExplorationController::publish_candidate_path(const PlannerResult &result) {
  nav_msgs::msg::Path path;
  path.header.frame_id = options_.frame_id_;
  path.header.stamp = clock_->now();
  if (result.usable()) {
    std::size_t point_index=0;
    for (const auto &xy : result.route.points) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = xy[0];
      pose.pose.position.y = xy[1];
      pose.pose.position.z = result.xyz.size()==result.route.points.size() ?
          result.xyz[point_index][2] : (base_ ? (*base_)[2] : 0.0);
      ++point_index;
      pose.pose.orientation.w = 1.0;
      path.poses.push_back(pose);
    }
  }
  switch (result.kind) {
    case PlannerKind::occupancy: output_.occupancy_plan(path); break;
    case PlannerKind::layer: output_.layer_plan(path); break;
    case PlannerKind::recovery_layer: output_.recovery_layer_plan(path); break;
    case PlannerKind::observation_turn:
    case PlannerKind::scan_direct: break;  // No validated path to display.
  }
}

void ExplorationController::reset_planned_route() {
  route_stage_reached_wall_.reset();
  path_processor_.clear();
  route_selection_target_.reset();
  selected_pct_.reset();
  selected_pct_observation_.reset();
  selected_pct_role_="none";
  selected_platform_frontier_=false;
  selected_fast_floor_=false;
  selected_floor_attempt_=0;
  selected_partial_=false;
  if (options_.frontier_source_=="pct") pct_markers_dirty_=true;
  route_skipped_nearby_ = 0;
  publish_planned_path({});
  nav_msgs::msg::Path empty;
  empty.header.frame_id = options_.frame_id_;
  empty.header.stamp = clock_->now();
  output_.occupancy_plan(empty);
  output_.layer_plan(empty);
  output_.recovery_layer_plan(empty);
}

bool ExplorationController::skip_nearby_route_waypoints() {
  if (!base_) return false;
  // Layer routes have already been staged with their geometry and tolerances.
  if (path_processor_.source() == "layer" || path_processor_.source() == "recovery_layer")
    return path_processor_.active();
  const XY position{(*base_)[0], (*base_)[1]};
  route_skipped_nearby_ += path_processor_.skip_within(position, options_.goal_reach_xy_);
  return path_processor_.active();
}

bool ExplorationController::layer_map_fresh() const {
  return shared_layer_ && shared_layer_->pct &&
      shared_layer_->published_wall_seconds.load()>0 &&
      wall_now()-shared_layer_->last_sensor_wall_seconds.load()<=options_.layer_timeout_;
}

PlanningSnapshot ExplorationController::planning_snapshot(
    const std::unordered_map<Cell,int,CellHash> &grid,
    const std::vector<XY> &obstacles) const {
  return {grid,obstacles,cfg_,*base_,options_.layer_body_height_,
          layer_map_fresh(),&map_.free_observation_frames(),shared_layer_.get(),
          map_.version(),
          raw_occupancy_wall_>0. && wall_now()-raw_occupancy_wall_<=options_.occupancy_timeout_?
              &raw_obstacles_:nullptr};
}

RoutePlanner::Viewpoints RoutePlanner::find_viewpoints(
    const PlanningSnapshot &snapshot, const XY &target, const PctFrontier *frontier,
    bool recovery, bool use_occupancy, bool use_layer, const Point &attitude) const {
  Viewpoints views;
  if (frontier) {
    for (const auto &point : frontier->observations)
      views.xy.push_back({point[0], point[1]});
    return views;  // Keep the PCT cluster's order and yaw indices.
  }
  if (recovery) {
    views.xy.push_back(target);
    return views;
  }
  if (use_occupancy)
    views.xy = observation_viewpoints(snapshot.grid, target, snapshot.settings, snapshot.scan_obstacles);
  if (use_layer) {
    auto &shared = *snapshot.shared_layer;
    LayerMapReadPhase lock(shared);
    const Point ground{target[0], target[1], snapshot.base[2] - snapshot.body_height};
    views.layer = shared.pct->observation_poses(shared.current_version.load(), snapshot.base,
        attitude, {ground});
    views.layer_error = shared.pct->last_error();
    for (const auto &view : views.layer)
      views.xy.push_back({view.stance[0], view.stance[1]});
  }
  std::sort(views.xy.begin(), views.xy.end(), [&](const auto &a, const auto &b) {
    const double da = xy_distance(a, target), db = xy_distance(b, target);
    return da == db ? a < b : da < db;
  });
  views.xy.erase(std::unique(views.xy.begin(), views.xy.end()), views.xy.end());
  return views;
}

RoutePlanner::Plans RoutePlanner::plan(const PlanningGoal &goal, const PlanningSnapshot &snapshot) const {
  auto candidates = plan_candidates(goal, snapshot);
  const auto *selected = select_plan(goal, candidates);
  const auto index = selected ? std::optional<std::size_t>(selected - candidates.data()) : std::nullopt;
  return {std::move(candidates), index};
}

bool ExplorationController::stage_route(const PlannerResult &raw,const RouteSelection &selection,
    const PlanningSnapshot &snapshot,std::string *failure) {
  PlannerResult chosen=raw;
  if(chosen.partial && navigation_goal_ &&
     navigation_goal_->target_segments>=static_cast<unsigned>(options_.navigation_segment_limit_)) {
    const std::vector<PctUnknownBlocker> origin{{*base_,0,chosen.goal.layer_version}};
    if(selection.frontier && selection.frontier->attempt)shared_layer_->pct->observation_task(
        chosen.goal.layer_version,"floor_reject_route",selection.frontier->id,*chosen.goal.observation_xyz,0.,0.,&origin);
    *failure="target_segment_budget_exhausted";return false;
  }

  if((chosen.kind==PlannerKind::layer || chosen.kind==PlannerKind::recovery_layer) && !raw.xyz.empty()) {
    try {chosen.xyz=prepare_reference_path(raw.xyz,options_.reference_duplicate_epsilon_);}
    catch(const std::invalid_argument &) {*failure="invalid_pct_reference";return false;}
    if(options_.reference_adaptive_sparsification_ && shared_layer_ && shared_layer_->pct && chosen.xyz.size()>2) {
      auto &shared=*shared_layer_;LayerMapReadPhase read(shared,true);
      if(read.ready()) {
        std::string diagnostic;
        chosen.xyz=shared.pct->prepare_reference(shared.current_version.load(),snapshot.base,chosen.xyz,
            chosen.goal.pct_floor,options_.reference_preparation_,&diagnostic);
        RCLCPP_INFO(logger_,"PCT adaptive reference: %s",diagnostic.c_str());
      } else RCLCPP_INFO(logger_,"PCT reference: retain dense points; committed map read unavailable");
    }
    if(options_.reference_geometry_optimization_ && shared_layer_ && shared_layer_->pct && chosen.xyz.size()>2) {
      auto &shared=*shared_layer_;LayerMapReadPhase read(shared,true);
      if(read.ready()) {
        std::string diagnostic;
        chosen.xyz=shared.pct->optimize_reference(shared.current_version.load(),snapshot.base,chosen.xyz,
            chosen.goal.pct_floor,options_.reference_geometry_,&diagnostic);
        RCLCPP_INFO(logger_,"PCT reference geometry: %s",diagnostic.c_str());
      } else RCLCPP_INFO(logger_,"PCT reference geometry: original fallback; map read unavailable");
    }
    chosen.route.points.clear();chosen.waypoints.clear();
    for(const auto &p:chosen.xyz){chosen.route.points.push_back({p[0],p[1]});chosen.waypoints.push_back({p[0],p[1]});}
    RCLCPP_INFO(logger_,"PCT reference prepared: input=%zu output=%zu backend_preprocess=%s",
        raw.xyz.size(),chosen.xyz.size(),options_.local_reference_preprocessing_?"true":"false");
  }
  const double minimum_travel=selection.detail=="pct_return_home"?options_.observation_goal_xy_tolerance_:
      (selection.stair_segment || selection.stair_climb || selection.detail=="pct_floor_ascent_frontier")?
      cross_layer_minimum_travel():options_.observation_min_distance_;
  const XY current_xy{snapshot.base[0],snapshot.base[1]};
  if(chosen.partial && chosen.goal.minimum_stop_ground && !chosen.xyz.empty() &&
     chosen.xyz.back()[2]-options_.layer_body_height_<*chosen.goal.minimum_stop_ground-1e-7) {
    *failure="ascent_segment_loses_support_height";return false;
  }
  std::vector<Point> ground_route;
  auto ascent_start=cross_ground_pose();
  if((selection.stair_climb || selection.stair_segment) && chosen.start_ground_z)
    ascent_start[2]=*chosen.start_ground_z;
  if((selection.detail=="pct_floor_ascent_frontier")) {
    if(!chosen.start_ground_z || chosen.xyz.empty()) {
      *failure="stair_start_support_unavailable";return false;
    }
  }
  if(!chosen.partial && options_.cross_layer_enabled_ && selection.frontier && chosen.kind==PlannerKind::layer &&
     !selection.platform_floor && (!options_.floor_exploration_ || selection.stair_climb || (selection.detail=="pct_floor_ascent_frontier") || policy_.cross_task_.engaged())) {
    ground_route=chosen.xyz;
    for(auto &p:ground_route)p[2]-=options_.layer_body_height_;

  }
  if(!selection.recovery && !chosen.waypoints.empty() &&
     xy_distance(current_xy,chosen.waypoints.back())<(chosen.partial?.25:minimum_travel)) {
    *failure="observation_position_too_close";return false;
  }
  if (!path_processor_.load(chosen.goal, chosen, selection.recovery, &snapshot)) {
    *failure = "route_staging_failed";
    return false;
  }
  if(recovery_.stair_reposition_ && recovery_.stair_reposition_->stage==StairReposition::Stage::forward &&
     chosen.kind==PlannerKind::layer) {
    const auto &failed=recovery_.stair_reposition_->start;
    const auto &points=path_processor_.xyz();
    Point from=*base_;
    bool blocked_departure=false;
    for(const auto &to:points) {
      const double dx=to[0]-from[0],dy=to[1]-from[1];
      if(std::hypot(dx,dy)>1e-6 && std::hypot(from[0]-failed[0],from[1]-failed[1])<=.20 &&
         scan_start_inflated(from,std::atan2(dy,dx))) {
        blocked_departure=true;
        break;
      }
      from=to;
    }
    if(blocked_departure) {
      path_processor_.clear();
      *failure="stair_retry_departure_inflated";
      return false;
    }
  }
  if (!accept_route(chosen, selection, ascent_start, ground_route)) {
    reset_planned_route();
    *failure = "observation_position_already_reached";
    return false;
  }
  return true;
}

bool ExplorationController::dispatch_floor_route(const FloorRoute &route, std::string *rejection) {
  if(rejection)rejection->clear();
  if(route.plan.partial)return false; // Cluster comparison owns complete routes only.
  static const std::unordered_map<Cell,int,CellHash> no_grid;
  static const std::vector<XY> no_obstacles;
  const RouteSelection selection{&route.frontier,route.detail,nullptr,route.started,false,
      false,false,(route.detail=="pct_frontier_fast" || (route.detail=="pct_frontier_review" && policy_.pct_frontiers_.fast_floor)),route.frontier.attempt,route.platform,std::nullopt};
  auto snapshot=planning_snapshot(no_grid,no_obstacles);
  auto plan=route.plan;
  // A cached ordinary approach still belongs to its original measured floor.
  // Recheck every vertex/edge in that band before handing it to SCAN/EGO.
  if(route.frontier.attempt && ordinary_frontier_policy(route.detail)) {
    const auto available=shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
        "floor_view_available",route.frontier.id,*plan.goal.observation_xyz,
        plan.goal.observation_yaw.value_or(0.));
    if(!available.ready) {
      if(rejection)*rejection=available.reason;
      RCLCPP_INFO(logger_,"Floor comparison station rejected: %s",available.reason.c_str());
      return false;
    }
    plan.goal.pct_floor=XY{policy_.floor_height_.value_or(route.frontier.frontier[2]),
                            options_.floor_height_tolerance_};
    if(std::abs(route.frontier.frontier[2]-(*plan.goal.pct_floor)[0])>(*plan.goal.pct_floor)[1]+1e-7) {
      if(rejection)*rejection="frontier_floor_changed";
      RCLCPP_INFO(logger_,"Floor comparison route rejected: frontier no longer belongs to current task floor");
      return false;
    }
  }
  if(!plan.xyz.empty() &&
     !shared_layer_->pct->route_ready(shared_layer_->current_version.load(),*base_,plan.xyz,
        plan.goal.pct_floor,plan.goal.xy_tolerance.value_or(options_.observation_goal_xy_tolerance_))) {
    const auto error=shared_layer_->pct->last_error();
    const bool geometry=error=="empty_path" || error=="invalid_point" ||
        error=="route_height_outside_floor" || error=="vertex_cost" ||
        error=="step_changed" || error=="shared_clearance" ||
        error.rfind("vertex:",0)==0 || error.rfind("edge_interior:",0)==0 ||
        error.rfind("non_adjacent_vertices:",0)==0 || error.rfind("parking:",0)==0;
    if(rejection)*rejection=error=="start_changed"?"pct_unsafe_start":
        geometry?"route_geometry:"+error:error.empty()?"route_revalidation_pending":error;
    RCLCPP_INFO(logger_,"Floor comparison route rejected by current geometry revalidation: %s",error.c_str());
    return false;
  }
  if(route.platform)snapshot.base[2]=(*route.platform)[0]+options_.layer_body_height_;
  std::string failure;
  const auto scope=policy_.pct_frontiers_.scope;
  const auto valid=policy_.pct_frontiers_.valid;
  const auto version=policy_.pct_frontiers_.version;
  // A route from the comparison's valid global query must not be reported
  // as the preceding empty/invalid local query, including at goal_sent.
  policy_.pct_frontiers_.scope=route.scope;
  policy_.pct_frontiers_.valid=true;
  policy_.pct_frontiers_.version=shared_layer_->current_version.load();
  const bool accepted=stage_route(plan,selection,snapshot,&failure);
  if(accepted)return true;
  policy_.pct_frontiers_.scope=scope;
  policy_.pct_frontiers_.valid=valid;
  policy_.pct_frontiers_.version=version;
  if(rejection)*rejection=failure;
  report("pct_floor_selection_pending",failure);return false;
}

bool ExplorationController::prepare_route(const XY &target,
    const std::unordered_map<Cell, int, CellHash> &grid,
    const std::vector<XY> &obstacles,
    const std::string &detail, double selection_score,
    const PctFrontier *pct_candidate,
    std::optional<Point> recovery_xyz,
    RecoveryRequest request,
    bool stair_short_action,
    std::optional<XY> platform_floor,
    std::string *selection_failure,
    std::vector<PctUnknownBlocker> *unknown_blockers,
    PctFrontier *blocked_goal,
    std::vector<FloorRoute> *floor_routes,
    std::vector<FloorComparison::Target> *goal_targets) {
  SelectionPhaseTimer route_timer(selection_timings_,"route_ms");
  std::optional<PctFrontier> comparison_frontier;
  if(floor_routes && pct_candidate) {
    comparison_frontier=*pct_candidate;pct_candidate=&*comparison_frontier;
  }
  const bool recovery = stair_short_action;
  if(recovery && base_ &&
     (request==RecoveryRequest::position || request==RecoveryRequest::delegate) &&
     xy_distance({(*base_)[0],(*base_)[1]},target)<=options_.recovery_goal_xy_tolerance_) {
    // SCAN would acknowledge a delegated target already inside the tolerance.
    recovery_.recovery_last_failure_="recovery_goal_already_within_tolerance";
    return false;
  }
  if (recovery && base_)
    recovery_.recovery_last_target_distance_ = xy_distance(
        {(*base_)[0], (*base_)[1]}, target);
  if (shared_layer_)
    layer_version_ = shared_layer_->current_version.load();
  const bool layer_fresh = layer_map_fresh();
  if (!layer_fresh) {
    report("waiting_for_layer_map");return false;
  }
  // A current-stance candidate is an observation, not a zero-length route.
  // Revalidate at the actual body pose/attitude before arming any turn.
  const bool ordinary_current=pct_candidate && pct_candidate->attempt && !recovery && base_ &&
      ordinary_frontier_policy(detail) &&
      std::any_of(pct_candidate->observations.begin(),pct_candidate->observations.end(),[&](const auto &p) {
        return std::hypot(p[0]-(*base_)[0],p[1]-(*base_)[1])<=1e-6;
      });
  if(ordinary_current) {
    LayerMapReadPhase lock(*shared_layer_);
    const auto version=shared_layer_->current_version.load();
    const auto checked=shared_layer_->pct->observation_poses(version,*base_,base_attitude_,
        {pct_candidate->frontier},false,std::nullopt,
        platform_floor?platform_floor:policy_.floor_height_?
            std::optional<XY>{{*policy_.floor_height_,options_.floor_height_tolerance_}}:std::nullopt,
        *base_,options_.observation_goal_xy_tolerance_,1);
    if(checked.empty()) {
      if(selection_failure)*selection_failure="stationary_view_no_longer_safe";
      const auto stance=std::find_if(pct_candidate->observations.begin(),pct_candidate->observations.end(),[&](const auto &p) {
        return std::hypot(p[0]-(*base_)[0],p[1]-(*base_)[1])<=1e-6;
      });
      shared_layer_->pct->observation_task(version,"floor_reject_view",pct_candidate->id,*stance);
      return false;
    }
    const auto recorded=shared_layer_->pct->observation_task(version,"floor_attempt",pct_candidate->id,
        *base_,checked.front().yaw);
    if(!recorded.ready) {
      if(selection_failure)*selection_failure="stationary_frontier_changed";return false;
    }
    ObservationTask task;task.frontier=*pct_candidate;task.began=wall_now();
    task.planned_pose=*base_;task.floor_attempt=pct_candidate->attempt;
    task.fast_floor=detail=="pct_frontier_fast";
    task.platform_frontier=platform_floor.has_value();
    observation_task_=std::move(task);
    if(policy_.cross_task_.engaged())policy_.cross_task_.exploring_platform(policy_.floor_height_.value_or(
        (*base_)[2]-options_.layer_body_height_));
    control_mode_=ExplorationMode::flat;
    report("observation_stationary_selected","verified_current_stance");return true;
  }
  const auto viewpoint_snapshot = planning_snapshot(grid, obstacles);
  auto views = route_planner_.find_viewpoints(
      viewpoint_snapshot, target, pct_candidate, recovery, false,layer_fresh,base_attitude_);
  if (!views.layer_error.empty())
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "PCT observation search: %s", views.layer_error.c_str());
  auto &viewpoints = views.xy;
  const auto &layer_views = views.layer;
  if (viewpoints.empty()) {
    if(selection_failure)*selection_failure="no_safe_observation_position";
    if (recovery) recovery_.recovery_last_failure_ = "no_safe_recovery_viewpoint";
    if (!recovery) suppressed_.push_back({target, wall_now() + options_.cooldown_});
    report("route_unavailable", "no_safe_observation_position");
    return false;
  }
  nav_msgs::msg::Path empty;
  empty.header.frame_id = options_.frame_id_;
  empty.header.stamp = clock_->now();
  output_.occupancy_plan(empty);
  output_.layer_plan(empty);
  output_.recovery_layer_plan(empty);
  auto snapshot = planning_snapshot(grid, obstacles);
  if(platform_floor && !recovery)snapshot.base[2]=(*platform_floor)[0]+options_.layer_body_height_;
  std::string failure = "no_planner_result";
  bool unsafe_start_failure = false;
  bool incompatible_failure = false;
  const auto selected_goal_id=++goal_id_;
  std::size_t attempted_viewpoints=0;
  std::size_t first_viewpoint=0;
  const bool fast_floor=pct_candidate && pct_candidate->id &&
      (detail=="pct_frontier_fast" || (detail=="pct_frontier_review" && policy_.pct_frontiers_.fast_floor));
  const int floor_attempt=pct_candidate && !recovery?pct_candidate->attempt:0;
  const bool ordinary_floor=floor_attempt && ordinary_frontier_policy(detail);
  const bool floor_search=floor_attempt && !recovery_.blocker_recovery_;
  const bool bounded_review=floor_attempt>1 && policy_.floor_review_started_ &&
      !policy_.cross_task_.engaged() && detail!="pct_floor_ascent_frontier";
  const double planning_started=wall_now();
  const auto reject_view=[&](std::size_t i,bool timeout=false,
                             const std::vector<PctUnknownBlocker> *blockers=nullptr) {
    if(pct_candidate && pct_candidate->route_band_single_pose && timeout)return;
    if(floor_search)shared_layer_->pct->observation_task(layer_version_,
        timeout?"floor_reject_view_timeout":"floor_reject_view",pct_candidate->id,
        pct_candidate->observations[i],0.,bounded_review?wall_now()-planning_started:0.,blockers);
    if(ordinary_floor && !timeout) {
      auto stance=pct_candidate->observations[i];stance[2]+=options_.layer_body_height_;
      const std::vector<PctUnknownBlocker> origin{{*base_,0,layer_version_}};
      shared_layer_->pct->observation_task(layer_version_,"floor_reject_route",pct_candidate->id,
          stance,0.,0.,&origin);
    }
  };
  PctObservationProgress *progress=nullptr;
  if(pct_candidate && !floor_attempt && detail!="pct_return_home" &&
     !(navigation_goal_ && detail==navigation_goal_->policy)) {
    const auto &key=detail;
    progress=pct_candidate->id?&pct_observation_progress_[pct_candidate->id]:&stair_route_progress_[key];
    const auto revision=pct_candidate->id?pct_candidate->revision:
        policy_.pct_frontiers_.geometry_version;
    if((pct_candidate->id && progress->revision!=revision) || progress->observations!=pct_candidate->observations ||
       progress->global!=policy_.pct_global_fallback_)
      *progress={revision,pct_candidate->observations,0,policy_.pct_global_fallback_};
    progress->revision=revision;
    first_viewpoint=progress->next;
  }
  bool search_timed_out=false;
  const bool stair_climb=detail=="pct_upward_support";
  const bool ascent_frontier=detail=="pct_floor_ascent_frontier";
  const bool cross_layer_target=pct_candidate && !ordinary_floor &&
      ((policy_.cross_task_.engaged() && policy_.cross_task_.phase()!="exploring_platform") || stair_climb);
  const bool stair_segment=options_.floor_exploration_ && (cross_layer_target || ascent_frontier) && !platform_floor;
  const auto departure_height=(stair_climb || ascent_frontier)?policy_.floor_height_:std::nullopt;
  const double minimum_travel=detail=="pct_return_home"?options_.observation_goal_xy_tolerance_:
      (cross_layer_target || ascent_frontier)?cross_layer_minimum_travel():options_.observation_min_distance_;
  const XY current_xy{(*base_)[0],(*base_)[1]};
  std::vector<std::pair<PlannerResult,std::size_t>> partial_fallbacks;
  const auto recorded_stance=[&](std::size_t i) {
    if(!stair_climb || !pct_candidate || !blocked_goal || blocked_goal->observations.empty())return true;
    const auto &a=blocked_goal->observations.front(),&b=pct_candidate->observations[i];
    return std::hypot(a[0]-b[0],a[1]-b[1])<1e-7 && std::abs(a[2]-b[2])<1e-7;
  };
  const auto log_dispatch_rejection=[&](const PlannerResult &chosen) {
    RCLCPP_WARN(logger_,
        "Route dispatch rejected: goal=%llu attempt=%llu policy=%s planner=%s partial=%s points=%zu reason=%s",
        static_cast<unsigned long long>(chosen.goal.goal_id),
        static_cast<unsigned long long>(chosen.goal.attempt_id),detail.c_str(),
        planner_name(chosen.kind),chosen.partial?"true":"false",chosen.xyz.size(),failure.c_str());
  };
  const auto dispatch_plan=[&](const PlannerResult &chosen,std::size_t i) {
    const RouteSelection selection{pct_candidate,detail,progress,planning_started,recovery,
        stair_segment,stair_climb,fast_floor,floor_attempt,platform_floor,departure_height};
    if(stage_route(chosen,selection,snapshot,&failure))return true;
    log_dispatch_rejection(chosen);
    reject_view(i);incompatible_failure=true;return false;
  };
  const auto collected_before=floor_routes?floor_routes->size():0;
  const auto view_limit=pct_candidate && pct_candidate->band_search?32u:(floor_attempt?3u:12u);
  for (std::size_t i = first_viewpoint; i < viewpoints.size() && attempted_viewpoints<view_limit; ++i) {
    if(pct_candidate && pct_round_deadline_>0. && wall_now()>=pct_round_deadline_) {
      if(selection_failure)*selection_failure="planning_budget_exhausted";
      pct_round_exhausted_=true;
      if(floor_attempt) {
        search_timed_out=true;
        break;
      }
      if(!partial_fallbacks.empty())break;
      return false;
    }
    if(progress)progress->next=i+1;
    PlanningGoal goal;
    if(pct_candidate && !recovery && detail!="pct_return_home" &&
       !navigation_target_available(pct_candidate->observations[i])) {
      failure="navigation_target_deferred";continue;
    }
    if(!recovery && xy_distance(current_xy,viewpoints[i])<minimum_travel) {
      reject_view(i);
      failure="observation_position_too_close";continue;
    }
    ++attempted_viewpoints;
    goal.goal_id = selected_goal_id;
    goal.attempt_id = ++planning_attempt_id_;
    goal.occupancy_version = map_.version();
    goal.layer_version = shared_layer_?shared_layer_->current_version.load():layer_version_;
    goal.target = target;
    goal.observation = viewpoints[i];
    goal.mode=stair_short_action?ExplorationMode::recovery:ordinary_floor?ExplorationMode::flat:
        stair_climb?ExplorationMode::cross_layer:control_mode_;
    if(platform_floor) goal.pct_floor=platform_floor;
    if(ordinary_floor && !platform_floor)
      goal.pct_floor=XY{policy_.floor_height_.value_or(pct_candidate->frontier[2]),
                          options_.floor_height_tolerance_};
    if(bounded_review || (pct_candidate && pct_candidate->route_band_single_pose))
      goal.pct_planning_deadline=pct_round_deadline_;
    goal.request_occupancy=false;
    goal.request_layer=true;
    // This fallback observes an existing platform; a failed view must not
    // become another ascent/partial-navigation recovery task.
    goal.allow_partial=floor_routes==nullptr && detail!="pct_platform_observation";
    goal.recovery_request=recovery?request:RecoveryRequest::position;
    goal.collect_unknown_blockers=unknown_blockers!=nullptr;
    goal.stair_segment=stair_segment;
    goal.require_observation=!stair_climb;
    if(detail=="pct_return_home")goal.require_observation=false;
    const bool support_escape=recovery && request==RecoveryRequest::delegate &&
        recovery_.blocker_recovery_ && recovery_.blocker_recovery_->unsafe_start &&
        recovery_.blocker_recovery_->action && !recovery_.blocker_recovery_->action->targeted;
    if(support_escape)goal.require_observation=false;
    if(recovery && request==RecoveryRequest::delegate && recovery_.blocker_recovery_ &&
       recovery_.blocker_recovery_->action && recovery_.blocker_recovery_->action->targeted)
      goal.require_observation=false; // Pure navigation to an observer/approach; scan is a later action.
    if(pct_candidate && !recovery && !ordinary_floor && !platform_floor && detail!="pct_return_home" &&
       (stair_climb || ascent_frontier || cross_layer_target)) {
      const auto support=shared_layer_->pct->point_check(goal.layer_version,*base_,false,
          std::nullopt,0.,false,std::nullopt,true);
      if(support.ready && support.ground_z) {
        double highest=*support.ground_z;
        if(navigation_goal_ && navigation_goal_->policy==detail && navigation_goal_->segment_ground)
          highest=std::max(highest,*navigation_goal_->segment_ground);
        goal.minimum_stop_ground=highest-.05;
      }
      else {failure="stair_start_support_unavailable";continue;}
    }
    // BlockPlanner tries the complete goal before offering any partial.
    // Keep fallback enabled after a segment: a failed complete-only retry
    // must not bypass the next safe partial search and jump straight to scanning.
    if(recovery && request==RecoveryRequest::delegate && recovery_.blocker_recovery_ &&
       recovery_.blocker_recovery_->action)
      goal.navigation_proposal=recovery_.blocker_recovery_->action->navigation_route;
    goal.recovery_yaw=base_yaw_.value_or(0.0);
    if(recovery && (request==RecoveryRequest::position || request==RecoveryRequest::delegate))
      goal.xy_tolerance=options_.recovery_goal_xy_tolerance_;
    else if(!recovery) goal.xy_tolerance=options_.observation_goal_xy_tolerance_;
    const auto layer_view=std::find_if(layer_views.begin(),layer_views.end(),[&](const auto &view) {
      return view.stance[0]==goal.observation[0] && view.stance[1]==goal.observation[1];
    });
    if(layer_view!=layer_views.end()) {
      goal.observation_xyz=layer_view->stance;
      goal.observation_yaw=layer_view->yaw;
    }
    if(recovery_xyz) goal.observation_xyz=*recovery_xyz;
    if(goal.recovery_request==RecoveryRequest::delegate && !goal.observation_xyz)
      goal.observation_xyz=Point{goal.observation[0],goal.observation[1],(*base_)[2]};
    goal.candidate.id=goal.goal_id;
    goal.candidate.source=recovery?CandidateSource::recovery:CandidateSource::occupancy_frontier;
    goal.candidate.frontier={target[0],target[1],(*base_)[2]-options_.layer_body_height_};
    if (pct_candidate) {
      goal.candidate.source=CandidateSource::layer_frontier;
      goal.candidate.frontier=pct_candidate->frontier;
      goal.candidate.surface=SurfaceLocation{pct_candidate->cell,pct_candidate->frontier[2]};
      goal.candidate.expected_gain=pct_candidate->gain;
      goal.observation_xyz=pct_candidate->observations[i];
      if(i<pct_candidate->observation_yaws.size())goal.observation_yaw=pct_candidate->observation_yaws[i];
      (*goal.observation_xyz)[2]+=options_.layer_body_height_;
    }
    if(ordinary_floor) {
      const auto available=shared_layer_->pct->observation_task(goal.layer_version,"floor_view_available",
          pct_candidate->id,*goal.observation_xyz,goal.observation_yaw.value_or(0.));
      if(!available.ready) {
        failure=available.reason;
        if(failure!="floor_candidate_context_missing")reject_view(i);
        continue;
      }
    }
    if(fast_floor) {
      const auto check=shared_layer_->pct->observation_task(goal.layer_version,"validate_fast_view",
          pct_candidate->id,*goal.observation_xyz,goal.observation_yaw.value_or(0.));
      if(!check.ready) {
        failure=check.reason;
        continue;
      }
    }
    goal.candidate.selection_score=selection_score;
    goal.candidate.map_version=pct_candidate?policy_.pct_frontiers_.version:map_.version();
    goal.candidate.allow_occupancy=goal.request_occupancy;
    goal.candidate.allow_layer=goal.request_layer;
    {
      std_msgs::msg::String message;
      std::ostringstream out;
      out << "{\"goal_id\":" << goal.goal_id << ",\"attempt_id\":"
          << goal.attempt_id << ",\"occupancy_version\":"
          << goal.occupancy_version << ",\"layer_version\":"
          << goal.layer_version << ",\"mode\":\""
          << mode_name(goal.mode) << "\",\"planner_mask\":\""
          << "layer"
          << "\",\"recovery_request\":\"" << recovery_request_name(goal.recovery_request)
          << "\",\"xy_tolerance\":" << (goal.xy_tolerance?std::to_string(*goal.xy_tolerance):"null") << ",\"x\":" << target[0] << ",\"y\":" << target[1]
          << ",\"observation_x\":" << goal.observation[0]
          << ",\"observation_y\":" << goal.observation[1]
          << ",\"candidate_source\":\"" << candidate_source_name(goal.candidate.source)
          << "\",\"target_z\":" << goal.candidate.frontier[2]
          << ",\"observation_yaw\":" << (goal.observation_yaw?std::to_string(*goal.observation_yaw):"null")
          << ",\"observation_z\":" << (goal.observation_xyz?(*goal.observation_xyz)[2]:(*base_)[2])
          << ",\"candidate_map_version\":" << goal.candidate.map_version
          << ",\"selection_policy\":" << json_string(detail)
          << ",\"observation_required\":" << (goal.require_observation?"true":"false")
          << ",\"allow_partial\":" << (goal.allow_partial?"true":"false")
          << ",\"floor_frontier_attempt\":" << floor_attempt
          << ",\"frontier_cluster_id\":" << (pct_candidate?pct_candidate->id:0)
          << ",\"selection_scope\":\"" << (pct_candidate?policy_.pct_frontiers_.scope:"recovery_or_occupancy") << "\""
          << ",\"selection_score\":" << goal.candidate.selection_score << '}';
      message.data = out.str();
      output_.planning_goal(message);
    }
    const auto plans = route_planner_.plan(goal, snapshot);
    const auto &results = plans.candidates;
    std::vector<PctUnknownBlocker> rejected_blockers;
    for (const auto &result : results) {
      const bool disconnection=result.failure_class==PlannerFailureClass::disconnected;
      const bool has_blockers=!result.unknown_blockers.empty();
      const bool first_flat_blocker=has_blockers && !cross_layer_target &&
          unknown_blockers && unknown_blockers->empty();
      if(floor_search && !result.usable())
        rejected_blockers.insert(rejected_blockers.end(),result.unknown_blockers.begin(),result.unknown_blockers.end());
      const bool compute_only=!result.usable() && result.failure_class==PlannerFailureClass::timeout && !has_blockers;
      if(pct_candidate && blocked_goal && (first_flat_blocker ||
         (blocked_goal->observations.empty() && (has_blockers || disconnection || compute_only)))) {
        *blocked_goal=*pct_candidate;
        blocked_goal->observations={pct_candidate->observations[i]};
        blocked_goal->observation_yaws.clear();
        if(goal.observation_yaw)blocked_goal->observation_yaws.push_back(*goal.observation_yaw);
      }
      if((!floor_search || has_blockers) && unknown_blockers && !result.usable() &&
         (cross_layer_target || !blocked_goal || first_flat_blocker) && recorded_stance(i))
        unknown_blockers->insert(unknown_blockers->end(),result.unknown_blockers.begin(),result.unknown_blockers.end());
      search_timed_out=search_timed_out || result.failure_class==PlannerFailureClass::timeout;
      if(pct_candidate && !floor_attempt && !cross_layer_target &&
         result.failure_class==PlannerFailureClass::timeout && !compute_only) {
        policy_.pct_timeout_pending_[pct_candidate->id]=wall_now()+2.;
        policy_.pct_timed_out_observers_[pct_candidate->observations[i]]=wall_now()+12.;
      }
      if (!recovery && !result.usable()) {
        if (result.failure_class == PlannerFailureClass::unsafe_start)
          unsafe_start_failure = true;
        else if (result.failure_class != PlannerFailureClass::unavailable &&
                 result.failure_class != PlannerFailureClass::timeout)
          incompatible_failure = true;
      }
      publish_candidate_path(result);
      std_msgs::msg::String message;
      std::ostringstream out;
      out << "{\"goal_id\":" << result.goal.goal_id
          << ",\"attempt_id\":" << result.goal.attempt_id
          << ",\"occupancy_version\":" << result.goal.occupancy_version
          << ",\"layer_version\":" << result.goal.layer_version
          << ",\"recovery_request\":\"" << recovery_request_name(result.goal.recovery_request)
          << "\",\"planner\":\"" << planner_name(result.kind)
          << "\",\"usable\":" << (result.usable() ? "true" : "false")
          << ",\"waypoints\":" << result.waypoints.size()
          << ",\"partial\":" << (result.partial?"true":"false")
          << ",\"complete_goal_plan\":" << (result.usable() && !result.partial?"true":"false")
          << ",\"planning_ms\":" << result.planning_ms
          << ",\"candidate_source\":\"" << candidate_source_name(result.goal.candidate.source) << "\""
          << ",\"backend\":" << result.backend_metadata
          << ",\"reason\":\"" << result.reason << "\""
          << ",\"failure_class\":\""
          << planner_failure_name(result.failure_class) << "\"";
      // Measurement-only geometry, serialized after the planning timer stops.
      out << ",\"route_xyz\":[";
      for(std::size_t i=0;i<result.xyz.size();++i) {
        if(i)out << ',';
        out << '[' << result.xyz[i][0] << ',' << result.xyz[i][1] << ',' << result.xyz[i][2] << ']';
      }
      out << ']';
      if (recovery) {
        out << ",\"target_distance\":" << recovery_.recovery_last_target_distance_;
      }
      out << ",\"failure_stage\":\"" << result.route.failure_stage << "\""
          << ",\"start_check\":" << admission_json(result.route.start_check)
          << ",\"goal_check\":" << safety_json(result.route.goal_check)
          << ",\"failed_connection\":" << safety_json(result.route.failed_connection.failure)
          << ",\"expanded_nodes\":" << result.route.expanded_nodes
          << ",\"rejected_missing_nodes\":" << result.route.rejected_missing_nodes
          << ",\"rejected_slope_edges\":" << result.route.rejected_slope_edges
          << ",\"rejected_corridor_edges\":" << result.route.rejected_corridor_edges
          << ",\"robot_radius\":" << cfg_.robot_radius
          << ",\"safety_margin\":" << cfg_.waypoint_safety_margin << '}';
      message.data = out.str();
      output_.planning_result(message);
      if (result.kind==PlannerKind::layer || result.kind==PlannerKind::recovery_layer)
        output_.layer_diagnostic(message);
      if (!result.usable()) {
        failure = result.reason;
        RCLCPP_INFO(logger_,
            "Route planning rejected: goal=%llu attempt=%llu planner=%s class=%s stage=%s reason=%s",
            static_cast<unsigned long long>(result.goal.goal_id),
            static_cast<unsigned long long>(result.goal.attempt_id),planner_name(result.kind),
            planner_failure_name(result.failure_class),result.route.failure_stage.c_str(),result.reason.c_str());
      }
    }
    const auto *chosen = plans.selected();
    if (!chosen) {
      bool retained_target=false;
      if(goal_targets && ordinary_floor && !unsafe_start_failure && !search_timed_out &&
         (failure=="pct_route_disconnected" || !rejected_blockers.empty())) {
        auto destination=*pct_candidate;
        destination.observations={pct_candidate->observations[i]};
        destination.observation_yaws=goal.observation_yaw?
            std::vector<double>{*goal.observation_yaw}:std::vector<double>{};
        destination.observation_gains=i<pct_candidate->observation_gains.size()?
            std::vector<double>{pct_candidate->observation_gains[i]}:std::vector<double>{};
        destination.observation_band_scores=i<pct_candidate->observation_band_scores.size()?
            std::vector<std::array<double,2>>{pct_candidate->observation_band_scores[i]}:
            std::vector<std::array<double,2>>{};
        destination.unknown_blockers=rejected_blockers;
        shared_layer_->pct->observation_task(goal.layer_version,"floor_preview_attempt",pct_candidate->id,
            *goal.observation_xyz,goal.observation_yaw.value_or(0.));
        goal_targets->push_back({std::move(destination),detail,platform_floor});
        shared_layer_->pct->observation_task(goal.layer_version,"floor_compare_exclude",pct_candidate->id,
            *goal.observation_xyz);
        retained_target=true;failure="target_navigation_required";
      }
      if(floor_search) {
        const auto endpoint=std::find_if(results.begin(),results.end(),[](const auto &result) {
          return result.kind==PlannerKind::layer;
        });
        if(endpoint==results.end() || endpoint->failure_class==PlannerFailureClass::unsafe_start ||
           endpoint->failure_class==PlannerFailureClass::unavailable)break;
        // A compute deadline does not refute this observation stance. Keep
        // its physical target for a bounded warm retry, without task failure.
        if(!retained_target && (endpoint->failure_class!=PlannerFailureClass::timeout || !rejected_blockers.empty()))
          reject_view(i,endpoint->failure_class==PlannerFailureClass::timeout,&rejected_blockers);
      }
      if (!recovery && unsafe_start_failure && !incompatible_failure) break;
      continue;
    }
    if(chosen->partial) {
      if(floor_routes) {failure="candidate_prefix_not_a_complete_route";continue;}
      partial_fallbacks.emplace_back(*chosen,i);
      continue; // Try the other complete routes before any advance.
    }
    if(floor_routes && ordinary_floor) {
      shared_layer_->pct->observation_task(goal.layer_version,"floor_preview_attempt",pct_candidate->id,
          *goal.observation_xyz,goal.observation_yaw.value_or(0.));
      const auto gain=i<pct_candidate->observation_gains.size()?pct_candidate->observation_gains[i]:
          pct_candidate->gain/cfg_.resolution;
      floor_routes->push_back({*chosen,*pct_candidate,detail,policy_.pct_frontiers_.scope,
                               planning_started,gain,platform_floor});
      floor_routes->back().direct=direct_floor_route(*chosen);
      if(i<pct_candidate->observation_band_scores.size())
        floor_routes->back().band_score=pct_candidate->observation_band_scores[i];
      // Band poses are already ordered by section and center distance. The
      // first complete non-detouring route wins inside this physical task.
      if(pct_candidate->band_search?!route_effort(*chosen,current_xy,gain,options_.pct_detour_excess_).detour:
          floor_routes->back().direct)return true;
      if(comparison_frontier && pct_candidate->direction_limited && !pct_candidate->route_band_single_pose && i+1==viewpoints.size() &&
         attempted_viewpoints<view_limit && wall_now()<pct_round_deadline_) {
        std::vector<PctUnknownBlocker> compared{{pct_candidate->frontier,0,goal.layer_version}};
        for(const auto &pose:pct_candidate->observations)compared.push_back({pose,0,goal.layer_version});
        const auto alternative=shared_layer_->pct->observation_task(goal.layer_version,"floor_compare_view",
            pct_candidate->id,*base_,base_yaw_.value_or(0.),pct_round_deadline_-wall_now(),&compared);
        if(alternative.ready && alternative.region) {
          auto &extended=*comparison_frontier;
          if(extended.observation_gains.empty())extended.observation_gains.resize(
              extended.observations.size(),extended.gain/cfg_.resolution);
          extended.observations.push_back(*alternative.region);
          extended.observation_yaws.push_back(alternative.yaw);
          extended.observation_gains.push_back(alternative.gain);
          if(alternative.band_score)extended.observation_band_scores.push_back(*alternative.band_score);
          viewpoints.push_back({(*alternative.region)[0],(*alternative.region)[1]});
        }
      }
      continue; // Long complete paths remain available while comparing other stances.
    }
    if(dispatch_plan(*chosen,i))return true;
  }
  // Search failure/exhaustion (including the shared budget) opens fallback.
  // No provisional segment is executed while a complete route is available.
  if(floor_routes && ordinary_floor) {
    if(floor_routes->size()>collected_before)return true;
  } else for(const auto &[partial,index]:partial_fallbacks)
    if(dispatch_plan(partial,index))return true;
  if (!recovery && !floor_attempt && !recovery_.blocker_recovery_ &&
      (!unknown_blockers || unknown_blockers->empty()) && (!blocked_goal || blocked_goal->observations.empty())) {
    if(pct_candidate && pct_candidate->id && !cross_layer_target) {
      pct_observation_progress_.erase(pct_candidate->id);
      policy_.pct_cooldowns_.push_back({pct_candidate->frontier,wall_now()+(search_timed_out?12.:options_.cooldown_)});
    }
    else if(!pct_candidate)suppressed_.push_back({target, wall_now() + options_.cooldown_});
  }
  if (recovery) recovery_.recovery_last_failure_ = failure;
  if(selection_failure)*selection_failure=failure;
  report("route_unavailable", failure);
  return false;
}

bool ExplorationController::accept_route(
    const PlannerResult &chosen, const RouteSelection &selection,
    const Point &ascent_start, const std::vector<Point> &ground_route) {
  const auto &goal = chosen.goal;
  const auto &target = goal.target;
  route_selection_target_ = target;
  selected_pct_=selection.frontier?std::optional<PctFrontier>(*selection.frontier):std::nullopt;
  if(selected_pct_ && (selected_pct_->id==0 || selection.stair_segment) && goal.observation_yaw)
    selected_pct_->observation_yaws={*goal.observation_yaw};
  selected_pct_observation_=selection.frontier?goal.observation_xyz:std::nullopt;
  selected_pct_role_=selection.frontier?pct_target_role(selection.detail,chosen.partial):"none";
  selected_platform_frontier_=selection.platform_floor && selection.frontier && selection.frontier->id;
  selected_fast_floor_=selection.fast_floor;
  selected_floor_attempt_=selection.floor_attempt;
  selected_partial_=chosen.partial;
  if (selection.frontier) pct_markers_dirty_=true;
  route_skipped_nearby_ = 0;
  if (!skip_nearby_route_waypoints()) return false;
  if(chosen.partial && selection.frontier) {
    if(!goal.observation_xyz || chosen.xyz.empty() ||
       !shared_layer_->pct->commit_progress(goal.layer_version,*goal.observation_xyz,
                                           chosen.xyz.back(),goal.pct_floor))return false;
    if(!navigation_goal_) {
      auto final_target=*selection.frontier;
      // Preserve the chosen final stance, not the first alternative stance.
      auto ground=*goal.observation_xyz;ground[2]-=options_.layer_body_height_;
      final_target.observations={ground};
      final_target.observation_yaws=goal.observation_yaw?std::vector<double>{*goal.observation_yaw}:std::vector<double>{};
      navigation_goal_=NavigationGoal{final_target,selection.detail,selection.platform_floor,chosen.unknown_blockers,0.};
    } else navigation_goal_->blockers=chosen.unknown_blockers;
    ++navigation_goal_->target_segments;
    navigation_goal_->compute_retries=0;
    navigation_goal_->segment_start=base_;
    if(chosen.start_ground_z)navigation_goal_->segment_ground=std::max(
        navigation_goal_->segment_ground.value_or(*chosen.start_ground_z),*chosen.start_ground_z);
    navigation_goal_->segment_evidence=navigation_dependency(*navigation_goal_).evidence;
    if(!navigation_goal_->best_remaining && base_) {
      auto final=navigation_goal_->target.observations.front();final[2]+=options_.layer_body_height_;
      navigation_goal_->best_remaining=std::hypot(std::hypot((*base_)[0]-final[0],(*base_)[1]-final[1]),(*base_)[2]-final[2]);
      navigation_goal_->best_height_error=std::abs((*base_)[2]-final[2]);
    }
    selected_floor_attempt_=0;
  }
  if(!chosen.partial && navigation_goal_ && selection.detail==navigation_goal_->policy)
    navigation_goal_.reset();
  if (selection.frontier) {
    if (selection.progress) selection.progress->next = 0;
    policy_.pct_timeout_pending_.erase(selection.frontier->id);
  }
  if (selection.floor_attempt && !chosen.partial) {
    const auto recorded=shared_layer_->pct->observation_task(goal.layer_version,"floor_attempt",
        selection.frontier->id,*goal.observation_xyz,goal.observation_yaw.value_or(0.));
    if(!recorded.ready) {
      RCLCPP_INFO(logger_,"Floor route no longer admits observation station: %s",recorded.reason.c_str());
      return false;
    }
    RCLCPP_INFO(logger_,"Floor %zu h=%.3f frontier %llu attempt=%d scope=%s map=%llu observer_ms=%.1f planning_ms=%.1f: route_ready",
        policy_.floor_number_,*policy_.floor_height_,static_cast<unsigned long long>(selection.frontier->id),
        selection.floor_attempt,policy_.pct_frontiers_.scope.c_str(),
        static_cast<unsigned long long>(policy_.pct_frontiers_.version),selection.frontier->observer_ms,
        1000.*(wall_now()-selection.started));
  }
  if(chosen.kind==PlannerKind::layer || chosen.kind==PlannerKind::recovery_layer)
    recovery_.startup_finished_=true;
  if(!selection.recovery)control_mode_ = goal.mode;
  if(selection.platform_floor && !selection.recovery)policy_.cross_task_.exploring_platform((*selection.platform_floor)[0]);
  const bool ordinary_floor=selection.floor_attempt && ordinary_frontier_policy(selection.detail);
  if(!chosen.partial && ordinary_floor && policy_.cross_task_.engaged()) {
    policy_.cross_task_.exploring_platform(policy_.floor_height_.value_or(ascent_start[2]));
    policy_.cross_priority_pending_=false;
    control_mode_=ExplorationMode::flat;
  } else if (!chosen.partial && selection.detail!="pct_platform_observation" &&
             policy_.adopt_ascent(ascent_start, ground_route, selection.departure_height,
                           selection.stair_climb ? goal.observation_yaw : std::nullopt,
                           selection.detail=="pct_floor_ascent_frontier")) {
    control_mode_ = ExplorationMode::cross_layer;
    ascent_observer_floor_.reset();
  }
  PlannedRoute sent_route;
  sent_route.points = path_processor_.waypoints();
  if(chosen.kind==PlannerKind::layer)publish_planned_path(chosen.route,&chosen.xyz);
  else if(chosen.kind==PlannerKind::scan_direct)publish_planned_path({});
  else publish_planned_path(sent_route);
  RCLCPP_INFO(logger_,
      "Route goal=%llu frontier=(%.2f, %.2f) observation=(%.2f, %.2f) planner=%s stages=%zu",
      static_cast<unsigned long long>(goal.goal_id), target[0], target[1],
      goal.observation[0], goal.observation[1], path_processor_.source().c_str(),
      path_processor_.waypoints().size());
  publish_target(path_processor_.current(),
                 selection.recovery ? "cross_layer_repositioning" : path_processor_.source() + "_route" +
                 (selection.detail == "low_yield_frontier" ? "_low_yield" : ""));
  if (selection.recovery) recovery_.recovery_last_failure_.clear();
  return true;
}

void ExplorationController::advance_route() {
  if (!path_processor_.active()) return;
  if (!path_processor_.advance()) reset_planned_route();
}

}  // namespace legbot_exploration
