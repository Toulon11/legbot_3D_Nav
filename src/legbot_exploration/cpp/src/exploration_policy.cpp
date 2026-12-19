#include "exploration_controller.hpp"
#include "exploration_controller_util.hpp"
#include "legbot_exploration/ascent_task_lifecycle.hpp"
#include "legbot_exploration/frontier_approach.hpp"

namespace legbot_exploration {

bool ExplorationController::refresh_exploration_height() {
  if(!options_.floor_exploration_ || !base_ || !layer_map_fresh())return false;
  LayerMapReadPhase lock(*shared_layer_);
  const auto version=shared_layer_->current_version.load();
  const auto support=shared_layer_->pct->point_check(version,*base_,false,std::nullopt,
      0.,false,std::nullopt,true);
  policy_.floor_confirmation_reason_=support.reason;
  if(!support.ready || !support.ground_z)return false;
  const double height=*support.ground_z;
  if(ascent_observer_floor_ && policy_.floor_height_ &&
     std::abs(height-(*ascent_observer_floor_)[0])<=(*ascent_observer_floor_)[1]+1e-7) {
    policy_.floor_confirmation_reason_="platform_observation_preserves_floor";
    return false;
  }
  if(policy_.floor_height_ &&
     std::abs(height-*policy_.floor_height_)<=options_.floor_height_tolerance_+1e-7) {
    const bool contact_reference=stable_four_foot_support(wall_now()) && stable_foot_height_ &&
        std::abs(height-*stable_foot_height_)<=.04+1e-7;
    // Contact geometry is expressed in the same estimated map frame. Once
    // four settled feet agree with measured support, use their plane rather
    // than retaining the nearest LiDAR sample's small height bias. This only
    // centres discovery: every candidate still uses its own measured G and
    // the unchanged footprint, clearance and route checks.
    const double reference=contact_reference?*stable_foot_height_:height;
    const double delta=std::abs(reference-*policy_.floor_height_);
    // The same floor can drift/tilt slightly in an estimated map frame. Keep
    // its identity and history, but re-centre the unchanged query band before
    // nearby ground falls outside it. Four settled, coplanar feet must agree
    // with measured map support; a new tread is not a floor re-anchor.
    if(policy_.floor_exploration_started_sim_ &&
       delta>=options_.floor_height_tolerance_*.25 &&
       contact_reference) {
      const double previous=*policy_.floor_height_;
      policy_.floor_height_=reference;
      // A settled query band is not proof that the whole physical platform
      // has no work. Stable measured support can refresh it after settlement.
      policy_.floor_complete_=false;
      policy_.floor_confirmation_reason_="stable_same_floor_reference_reanchored";
      policy_.pct_frontiers_.valid=false;policy_.pct_global_fallback_=false;
      policy_.pct_next_candidate_=0;policy_.floor_work_checked_version_=0;
      floor_comparison_.reset();empty_since_.reset();
      RCLCPP_INFO(logger_,"Same floor reference reanchored band=%zu previous=%.5f current=%.5f feet=%.5f; task and history retained",
          policy_.floor_number_,previous,reference,*stable_foot_height_);
      return true;
    }
    return false;
  }
  // An incidental tread reached by an ordinary route/recovery is not the
  // completion of that ordinary task. Keep its original floor query, timers,
  // cooldowns and pending frontier records; the map still queries at the real
  // sensor height and every route starts at the actual robot pose.
  if(policy_.floor_height_ && !policy_.floor_complete_ &&
     policy_.floor_exploration_started_sim_ && !skipping_start_floor()) {
    policy_.floor_confirmation_reason_="unfinished_floor_preserved_on_tread";
    policy_.pct_global_fallback_=true;
    policy_.floor_work_checked_version_=0;
    return false;
  }
  policy_.finish_floor_selection_wait(wall_now());
  ascent_observer_floor_.reset();
  policy_.enter_floor(height);
  const auto entered=shared_layer_->pct->observation_task(version,"enter_frontier_floor",0,
      {(*base_)[0],(*base_)[1],height},0.,options_.floor_height_tolerance_);
  height_review_status_=entered.metadata;
  // A height band is a scheduling reference, not the end of the accepted
  // ascent. Preserve its progress and offer safe upward work before rail views.
  policy_.cross_priority_pending_=(policy_.cross_task_.engaged() || policy_.cross_task_.deferred()) &&
      policy_.cross_task_.phase()!="exploring_platform";
  policy_.cross_deferred_checked_=false;
  control_mode_=(policy_.cross_task_.engaged() || policy_.cross_task_.deferred())?ExplorationMode::cross_layer:ExplorationMode::flat;
  empty_since_.reset();
  pct_observation_progress_.clear();
  stair_route_progress_.clear();
  RCLCPP_INFO(logger_,"Exploration height band %zu reference %.3f m",policy_.floor_number_,height);
  return true;
}

void ExplorationPolicy::schedule_global() {
  pct_global_fallback_=true;
  pct_next_candidate_=0;
  pct_failed_local_rounds_=0;
  pct_local_failure_since_=0.;
  ++pct_local_fallback_count_;
}

void ExplorationPolicy::enter_floor(double ground) {
  floor_height_=ground;
  cross_priority_rounds_=0;
  ++floor_number_;
  floor_complete_=false;
  floor_exploration_started_sim_.reset();floor_exploration_started_wall_.reset();
  floor_exploration_ended_sim_.reset();floor_exploration_ended_wall_.reset();
  floor_selection_wait_started_.reset();
  floor_longest_selection_wait_ms_=0.;
  floor_review_started_.reset();
  floor_review_elapsed_=0.;
  floor_review_resolved_=floor_known_barriers_=0;
  pct_global_fallback_=false;
  pct_next_candidate_=0;
  pct_cooldowns_.clear();
  failed_stair_observers_.clear();
  pct_timeout_pending_.clear();
  pct_timed_out_observers_.clear();
}

void ExplorationPolicy::finish_floor_selection_wait(double now) {
  if(floor_review_started_) {
    floor_review_elapsed_+=now-*floor_review_started_;
    floor_review_started_.reset();
  }
  if(!floor_selection_wait_started_)return;
  floor_longest_selection_wait_ms_=std::max(floor_longest_selection_wait_ms_,
      1000.*(now-*floor_selection_wait_started_));
  floor_selection_wait_started_.reset();
}

ExplorationPolicy::RankedFrontiers ExplorationPolicy::rank_frontiers(
    double current, const Point &ground, std::optional<double> yaw,
    const Settings &settings, double direction_weight) {
  pct_cooldowns_.erase(std::remove_if(pct_cooldowns_.begin(),pct_cooldowns_.end(),
      [current](const auto &c){return c.expiry<=current;}),pct_cooldowns_.end());
  for(auto it=pct_timeout_pending_.begin();it!=pct_timeout_pending_.end();)
    if(it->second<=current)it=pct_timeout_pending_.erase(it);else ++it;
  for(auto it=pct_timed_out_observers_.begin();it!=pct_timed_out_observers_.end();)
    if(it->second<=current)it=pct_timed_out_observers_.erase(it);else ++it;
  cross_filtered_observers_=0;
  const bool protect_deferred_progress=cross_task_.deferred() && cross_task_.rise()>=cross_task_.minimum_rise*.5 &&
      cross_task_.at_progress(ground);
  const auto cooling=[&](const auto &c) {
    return std::any_of(pct_cooldowns_.begin(),pct_cooldowns_.end(),[&](const auto &old) {
      return xy_distance({c.frontier[0],c.frontier[1]},{old.xyz[0],old.xyz[1]})<0.75 &&
          std::abs(c.frontier[2]-old.xyz[2])<0.16;
    });
  };
  RankedFrontiers ranked;
  auto &candidates = ranked.candidates;
  for (const auto &c:pct_frontiers_.clusters) {
    if (c.observations.empty()) continue;
    ++ranked.considered;
    if (cooling(c)) {++ranked.suppressed;continue;}
    std::vector<std::pair<double,std::size_t>> ordered;
    for(std::size_t i=0;i<c.observations.size();++i) {
      const auto &p=c.observations[i];
      if(pct_timed_out_observers_.count(p))continue;
      if(((cross_task_.engaged() || cross_task_.deferred()) && (observer_failed(p,current) || !cross_task_.allows(p))) ||
         (protect_deferred_progress && p[2]<cross_task_.highest_height()-cross_task_.height_slack)) {
        ++cross_filtered_observers_;continue;
      }
      ordered.emplace_back(std::hypot(std::hypot(p[0]-ground[0],p[1]-ground[1]),p[2]-ground[2]),i);
    }
    if(ordered.empty())continue;
    if(!pct_frontiers_.fast_floor)std::sort(ordered.begin(),ordered.end());
    auto filtered=c;
    filtered.observations.clear();filtered.observation_yaws.clear();filtered.observation_gains.clear();
    filtered.observation_band_scores.clear();
    for(const auto &entry:ordered) {
      filtered.observations.push_back(c.observations[entry.second]);
      if(c.observation_yaws.size()==c.observations.size())
        filtered.observation_yaws.push_back(c.observation_yaws[entry.second]);
      if(c.observation_gains.size()==c.observations.size())
        filtered.observation_gains.push_back(c.observation_gains[entry.second]);
      if(c.observation_band_scores.size()==c.observations.size())
        filtered.observation_band_scores.push_back(c.observation_band_scores[entry.second]);
    }
    const auto &nearest=filtered.observations.front();
    const double heading=yaw?1.-std::cos(std::atan2(nearest[1]-ground[1],nearest[0]-ground[0])-*yaw):0.;
    const double score=settings.frontier_gain_weight*std::log1p(c.gain)-
        settings.path_cost_weight*ordered.front().first-direction_weight*heading;
    candidates.emplace_back(score,std::move(filtered));
  }
  std::sort(candidates.begin(),candidates.end(),[](const auto &a,const auto &b) {
    return a.first==b.first?a.second.id<b.second.id:a.first>b.first;
  });
  return ranked;
}

bool ExplorationPolicy::observer_failed(const Point &point,double current) const {
  return std::any_of(failed_stair_observers_.begin(),failed_stair_observers_.end(),[&](const auto &entry) {
    const auto &[old,expiry]=entry;
    return expiry>current && std::hypot(point[0]-old[0],point[1]-old[1])<=.20 &&
        std::abs(point[2]-old[2])<=.05;
  });
}


bool ExplorationPolicy::adopt_ascent(
    const Point &start, const std::vector<Point> &route,
    std::optional<double> departure_height, std::optional<double> yaw,bool scheduled_ascent) {
  if (route.empty()) return false;
  cross_deferred_checked_ = false;
  if (cross_task_.deferred()) {
    auto replacement = cross_task_;
    if (cross_task_.at_progress(start)) replacement.resume();
    else {
      if (route.back()[2] - start[2] < cross_task_.minimum_rise) return false;
      replacement.clear();
    }
    if (!replacement.accept(start, route, departure_height,scheduled_ascent)) return false;
    cross_task_ = std::move(replacement);
  } else if (!cross_task_.accept(start, route, departure_height,scheduled_ascent)) {
    return false;
  }
  if (yaw) cross_task_.set_ascent_yaw(*yaw);
  cross_priority_pending_=true;
  cross_priority_rounds_=0; // An admitted route creates a new motion task.
  return true;
}

std::optional<XY> ExplorationController::current_pct_floor() const {
  if(!options_.floor_exploration_ || !policy_.floor_height_)return std::nullopt;
  return XY{*policy_.floor_height_,options_.floor_height_tolerance_};
}

bool ExplorationController::settle_unavailable_floor_cluster(std::uint64_t id,const char *reason,
    std::optional<Point> viewpoint,
    double planning_ms) {
  LayerMapReadPhase lock(*shared_layer_);
  if(viewpoint)(*viewpoint)[2]+=options_.layer_body_height_;
  const auto result=shared_layer_->pct->observation_task(shared_layer_->current_version.load(),reason,id,
                                                        viewpoint.value_or(*base_),0.,viewpoint?1.:0.);
  if(!result.ready)return false;
  if(std::string_view(reason)=="floor_known_barrier" && result.floor_attempt=="blacklisted")
    ++policy_.floor_known_barriers_;
  pct_observation_progress_.erase(id);
  const auto cluster=std::find_if(policy_.pct_frontiers_.clusters.begin(),policy_.pct_frontiers_.clusters.end(),
                                  [id](const auto &c){return c.id==id;});
  RCLCPP_INFO(logger_,
      "Height band %zu h=%.3f frontier %llu attempt=%d scope=%s map=%llu observer_ms=%.1f planning_ms=%.1f: %s (%s)",
      policy_.floor_number_,policy_.floor_height_.value_or(0.),static_cast<unsigned long long>(id),
      cluster==policy_.pct_frontiers_.clusters.end()?0:cluster->attempt,policy_.pct_frontiers_.scope.c_str(),
      static_cast<unsigned long long>(policy_.pct_frontiers_.version),
      cluster==policy_.pct_frontiers_.clusters.end()?0.:cluster->observer_ms,planning_ms,
      result.floor_attempt.c_str(),reason);
  return true;
}

double ExplorationController::cross_layer_minimum_travel() const {
  return options_.observation_goal_xy_tolerance_+shared_layer_->xy_resolution;
}

const char *ExplorationController::floor_stair_motion_wait(double current) const {
  if(!base_yaw_ || current-yaw_wall_>options_.odom_timeout_)return "fresh_heading";
  // Executed routes release ownership only after SCAN's controlled-stop ACK.
  // Ordinary exploration has no second inertial-settling gate; ascending
  // selection must use the same contract. Roll/pitch jitter on a tread must
  // not indefinitely prevent planning the next publicly checked route.
  return nullptr;
}

bool ExplorationController::try_upward_support(PctFrontier *blocked,
                                               std::optional<double> minimum_height) {
  const auto &views=policy_.pct_frontiers_.upward_support_targets;
  auto *outcome=&policy_.upward_result_;
  PctFrontier candidate;
  candidate.revision=policy_.pct_frontiers_.version;
  for(const auto &view:views) {
    if(minimum_height && view.ground[2]<*minimum_height)continue;
    const auto cooldown=policy_.pct_timed_out_observers_.find(view.ground);
    if((cooldown!=policy_.pct_timed_out_observers_.end() && cooldown->second>wall_now()) ||
       ((policy_.cross_task_.engaged() || policy_.cross_task_.deferred()) && (!policy_.cross_task_.allows(view.ground) ||
                                  policy_.observer_failed(view.ground,wall_now()))))continue;
    candidate.observations.push_back(view.ground);
    candidate.observation_yaws.push_back(view.yaw);
  }
  if(candidate.observations.empty()) {
    if(outcome)*outcome=views.empty()?"no_candidates":"candidates_filtered";
    return false;
  }
  candidate.frontier=candidate.observations.front();
  static const std::unordered_map<Cell,int,CellHash> no_grid;
  static const std::vector<XY> no_obstacles;
  pct_round_deadline_=wall_now()+options_.pct_round_budget_;
  pct_round_exhausted_=false;
  std::string failure;
  std::vector<PctUnknownBlocker> route_blockers;
  const bool ready=prepare_route({candidate.frontier[0],candidate.frontier[1]},no_grid,no_obstacles,
      "pct_upward_support",0.,&candidate,std::nullopt,RecoveryRequest::position,false,std::nullopt,&failure,
      blocked?&route_blockers:nullptr,blocked);
  if(blocked && !blocked->observations.empty())policy_.pct_frontiers_.unknown_blockers=std::move(route_blockers);
  if(!ready && failure=="pct_planning_timeout" && blocked && !blocked->observations.empty() &&
     policy_.pct_frontiers_.unknown_blockers.empty()) {
    navigation_goal_=NavigationGoal{*blocked,"pct_upward_support",std::nullopt,{},wall_now()+.25};
    navigation_goal_->full_first=true;
    if(outcome)*outcome="planning_compute_retry";
    report("navigation_compute_retry","complete_route_budget");return true;
  }
  const char *key="pct_upward_support";
  const auto progress=stair_route_progress_.find(key);
  if(!ready && progress!=stair_route_progress_.end() && progress->second.next<progress->second.observations.size())
    pct_stair_search_pending_=true;
  if(outcome)*outcome=ready?"route_ready":(failure.empty()?"route_unavailable":failure);
  return ready;
}

bool ExplorationController::skipping_start_floor() const {
  return options_.skip_start_floor_exploration_ && options_.cross_layer_enabled_ && options_.floor_exploration_ && policy_.floor_number_==1;
}

void ExplorationController::dispatch_ascent_targets(bool can_send,
    const char *waiting_state) {
  if(!can_send || !options_.cross_layer_enabled_) {
    report(waiting_state);return;
  }
  const double current=wall_now();
  if(resume_deferred_navigation(current))return;
  if(const auto *wait=floor_stair_motion_wait(current)) {
    report(waiting_state,wait);return;
  }
  const auto version=shared_layer_->current_version.load();
  if(!shared_layer_->pct->start_ready(version,*base_)) {
    const auto check=shared_layer_->pct->point_check(version,*base_);
    if(begin_blocker_recovery({}, {}, true, 0, "pct_stair_start", check.reason))
      report("pct_stair_start_recovery",check.reason);
    else report("pct_waiting_for_ascent",check.reason);
    return;
  }
  // Finish a bounded observer search before polling the exhausted upper
  // cuts again. Alternating query scopes must not restart its cursor.
  if(ascent_observer_search_ && ascent_observer_search_->pending &&
     try_ascent_platform_observation())return;
  auto ascent_floor=current_pct_floor();
  if(ascent_observer_floor_) {
    const auto support=shared_layer_->pct->point_check(version,*base_,false,std::nullopt,0.,false,
        std::nullopt,true);
    if(support.ready && support.ground_z &&
       std::abs(*support.ground_z-(*ascent_observer_floor_)[0])<=(*ascent_observer_floor_)[1]+1e-7)
      ascent_floor=XY{*support.ground_z,options_.floor_height_tolerance_};
  }
  auto ascent_frontiers=selection_phase(selection_timings_,"ascent_frontiers_ms",[&] {
    return shared_layer_->pct->frontiers(version,*base_,cross_layer_minimum_travel(),std::nullopt,
        options_.pct_query_budget_,std::nullopt,ascent_floor,false,std::nullopt,
        policy_.frontier_view_limits(options_.pct_floor_view_limits_,true,shared_layer_->max_step_height),
        base_yaw_,true,{},false,ascent_observer_floor_.has_value());
  });
  if(!ascent_frontiers.valid) {
    RCLCPP_WARN_THROTTLE(logger_,*clock_,5000,"PCT ascent query failed: %s",
        ascent_frontiers.error.c_str());
    report("pct_frontier_unavailable",ascent_frontiers.error.empty()?
        "pct_ascent_query":std::string("pct_ascent_query: ")+ascent_frontiers.error);return;
  }
  policy_.pct_frontiers_=std::move(ascent_frontiers);
  last_frontier_cells_=policy_.pct_frontiers_.frontier_cells;
  last_frontier_clusters_=policy_.pct_frontiers_.clusters.size();
  last_candidate_goals_=last_suppressed_goals_=0;
  pct_markers_dirty_=true;
  PctFrontier blocked;
  if(!policy_.pct_frontiers_.support_progress_only && try_upward_support(&blocked))return;
  const auto selected=select_exploration_target(std::nullopt,FrontierMode::floor_ascent);
  if(selected==FrontierSelection::dispatched || selected==FrontierSelection::recovery ||
     navigation_goal_ || recovery_.blocker_recovery_ || observation_task_ || active_ || path_processor_.active())return;
  // Unparkable high surface hints are a fallback, not competitors that
  // preempt an independently valid stair observation task.
  if(policy_.pct_frontiers_.support_progress_only) {
    if(policy_.pct_frontiers_.query_pending) {
      report(waiting_state,"ascent_frontier_search_pending");return;
    }
    if(try_upward_support(&blocked))return;
  }
  const auto &support_failure=policy_.upward_result_;
  if(support_failure=="pct_planning_timeout" || support_failure=="planning_budget_exhausted" ||
     support_failure=="pct_route_disconnected") {
    // Do not let remaining high-cut viewpoints monopolize every round after
    // a native search failure. Give the nearer cut its turn immediately.
    const auto alternative=shared_layer_->pct->observation_task(version,"advance_ascent_slice",0,*base_);
    stair_route_progress_.erase("pct_upward_support");
    pct_stair_search_pending_=alternative.ready;
    if(alternative.ready) {
      report(waiting_state,"try_next_ascent_slice_after_route_failure");return;
    }
  }
  // A failed route to a measured high target is enough to try a nearer cut;
  // an unfinished frontier query on that far cut must not force a scan first.
  const bool support_route_failed=!policy_.pct_frontiers_.upward_support_targets.empty() &&
      policy_.upward_result_!="candidates_filtered" && !pct_stair_search_pending_;
  const bool supports_exhausted=policy_.pct_frontiers_.upward_support_targets.empty() &&
      !policy_.pct_frontiers_.support_query_pending;
  if((!policy_.pct_frontiers_.query_pending || support_route_failed || supports_exhausted) &&
     !pct_stair_search_pending_) {
    const auto alternative=shared_layer_->pct->observation_task(version,"advance_ascent_slice",0,*base_);
    if(alternative.ready) {
      pct_stair_search_pending_=true;
      report(waiting_state,"try_next_ascent_slice");return;
    }
  }
  // Finish the finite support pass before choosing which rejected footprint
  // to review; each batch resumes its cursor, rather than restarting forever.
  if(policy_.pct_frontiers_.support_query_pending && !pct_stair_search_pending_) {
    report(waiting_state,"support_search_pending");return;
  }
  // A pending frontier query must not starve an independent safe action or
  // the targeted evidence review required by the measured next support.
  if(!policy_.pct_frontiers_.unknown_blockers.empty() &&
     begin_blocker_recovery(blocked,policy_.pct_frontiers_.unknown_blockers,true,0,"pct_ascent_blocker"))return;
  if(!policy_.pct_frontiers_.query_pending && !pct_stair_search_pending_ &&
     !policy_.pct_frontiers_.support_query_pending &&
     try_ascent_platform_observation())return;
  report(waiting_state,policy_.pct_frontiers_.query_pending || pct_stair_search_pending_?
      "candidate_search_pending":"no_safe_ascending_target");
}

bool ExplorationController::try_ascent_platform_observation() {
  if(!base_ || !policy_.floor_height_)return false;
  // This is only a completion-stage fallback. New-platform priority rounds
  // must still yield to the existing ordinary exploration owner.
  if(!policy_.floor_complete_) {ascent_observer_search_.reset();return false;}
  // These are discovery/transit bounds, not a larger traversable step or
  // parking tolerance. Native PCT must validate the entire connecting route
  // inside this band, plus every original clearance/footprint/step check.
  const XY band{*policy_.floor_height_,shared_layer_->max_step_height};
  if(band[1]<=options_.floor_height_tolerance_)return false;
  const auto geometry=policy_.pct_frontiers_.geometry_version;
  const auto same_search=[&] {
    return ascent_observer_search_ &&
        std::abs(ascent_observer_search_->band[0]-band[0])<=1e-7 &&
        std::abs(ascent_observer_search_->band[1]-band[1])<=1e-7 &&
        std::hypot(ascent_observer_search_->anchor[0]-(*base_)[0],
                   ascent_observer_search_->anchor[1]-(*base_)[1])<=.25;
  };
  if(same_search() && !ascent_observer_search_->pending &&
     ascent_observer_search_->geometry==geometry)return false;
  if(!same_search())ascent_observer_search_=AscentObserverSearch{band,*base_,geometry,true};
  const auto version=shared_layer_->current_version.load();
  auto batch=selection_phase(selection_timings_,"ascent_observer_ms",[&] {
    return shared_layer_->pct->frontiers(version,*base_,cross_layer_minimum_travel(),
        std::nullopt,options_.pct_query_budget_,std::nullopt,current_pct_floor(),false,band,
        policy_.frontier_view_limits(options_.pct_floor_view_limits_,false,shared_layer_->max_step_height),
        base_yaw_,false,{},false,true);
  });
  if(!batch.valid) {
    ascent_observer_search_->pending=true;
    report("pct_ascent_observation_pending",batch.error);return true;
  }
  policy_.pct_frontiers_=std::move(batch);
  const auto route_band=policy_.pct_frontiers_.platform_floor.value_or(band);
  const auto result=select_exploration_target(route_band,FrontierMode::platform_observation);
  if(result==FrontierSelection::dispatched) {
    ascent_observer_floor_=route_band;
    RCLCPP_INFO(logger_,"Ascent observer fallback selected bounded platform view band=[%.3f,%.3f]; original physical safety and failure history retained",
        route_band[0]-route_band[1],route_band[0]+route_band[1]);
    ascent_observer_search_.reset();return true;
  }
  const bool pending=result==FrontierSelection::pending || policy_.pct_frontiers_.query_pending;
  ascent_observer_search_->pending=pending;
  ascent_observer_search_->geometry=policy_.pct_frontiers_.geometry_version;
  if(pending) {
    report("pct_ascent_observation_pending","bounded_platform_view_search");return true;
  }
  RCLCPP_INFO(logger_,"Ascent observer fallback exhausted band=[%.3f,%.3f] geometry=%llu; no retry without changed geometry or position",
      band[0]-band[1],band[0]+band[1],static_cast<unsigned long long>(ascent_observer_search_->geometry));
  return false;
}

FloorViewLimits ExplorationPolicy::frontier_view_limits(
    FloorViewLimits limits, bool ascending, double max_step) const {
  if (ascending) {
    limits.max_attempts = 4;
    limits.max_step = std::min(.16, max_step);
    limits.min_rise = cross_task_.minimum_rise;
  }
  return limits;
}

bool ExplorationController::direct_floor_route(const PlannerResult &plan) {
  if (!base_ || plan.partial || plan.xyz.empty() || !shared_layer_ ||
      plan.goal.layer_version!=shared_layer_->current_version.load()) return false;
  const Point target=plan.xyz.back();
  const double distance=std::hypot(target[0]-(*base_)[0],target[1]-(*base_)[1]);
  if (distance>cfg_.local_search_radius) return false;
  const auto effort=route_effort(plan,{(*base_)[0],(*base_)[1]},1.);
  // Absolute extra metres are independent of the target distance. A low
  // excess still needs a physically safe straight connection below.
  const double resolution=shared_layer_->xy_resolution;
  if (effort.excess>options_.pct_detour_excess_) return false;
  const int count=std::max(1,static_cast<int>(std::ceil(distance/(resolution*.25))));
  std::vector<Point> line;
  for (int i=0;i<=count;++i) {
    const double t=static_cast<double>(i)/count;
    line.push_back({(*base_)[0]+t*(target[0]-(*base_)[0]),
                    (*base_)[1]+t*(target[1]-(*base_)[1]),
                    (*base_)[2]+t*(target[2]-(*base_)[2])});
  }
  return shared_layer_->pct->route_ready(plan.goal.layer_version,*base_,line,
      policy_.floor_height_?std::optional<XY>{{*policy_.floor_height_,options_.floor_height_tolerance_}}:std::nullopt,
      options_.observation_goal_xy_tolerance_);
}

// Return true only while a bounded probe owns the retained route candidates.
bool ExplorationController::review_nearby_floor_routes(FloorComparison &comparison,std::string &reason) {
  const auto direct=[&] {return std::any_of(comparison.routes.begin(),comparison.routes.end(),
      [](const auto &route){return route.direct && !route.plan.partial;});};
  if(comparison.near_review_done || (!comparison.near_review && direct()))return false;
  if(!comparison.near_review) {
    comparison.near_review=true;comparison.near_review_began=wall_now();
    RCLCPP_INFO(logger_,"Near frontier review started retained_routes=%zu radius=%.2f compute_budget=%.3f wait_budget=%.3f",
        comparison.routes.size(),options_.pct_near_review_radius_,options_.pct_near_review_budget_,options_.pct_near_review_wait_budget_);
  }
  const auto stop=[&](const char *why) {
    comparison.near_review_done=true;reason=why;
    RCLCPP_INFO(logger_,"Near frontier review finished reason=%s clusters=%zu compute_ms=%.1f wait_ms=%.1f",
        why,comparison.near_reviewed.size(),1000.*comparison.near_review_compute,1000.*(wall_now()-comparison.near_review_began));
    return false;
  };
  const double began=wall_now();
  if(comparison.near_review_compute>=options_.pct_near_review_budget_)return stop("near_review_compute_budget");
  if(began>=comparison.near_review_began+options_.pct_near_review_wait_budget_)return stop("near_review_wait_budget");
  if(comparison.near_reviewed.size()>=static_cast<std::size_t>(options_.pct_near_review_clusters_))return stop("near_review_cluster_limit");
  const double deadline=std::min({began+options_.pct_query_budget_,
      began+options_.pct_near_review_budget_-comparison.near_review_compute,
      comparison.near_review_began+options_.pct_near_review_wait_budget_});
  auto limits=policy_.frontier_view_limits(options_.pct_floor_view_limits_,false,shared_layer_->max_step_height);
  limits.review_remaining=deadline-began;
  // Spend this separate budget on unresolved local tasks, not the far routes
  // we already planned and retained during the normal comparison.
  auto excluded=comparison.near_reviewed;
  for(const auto &route:comparison.routes)if(!route.plan.partial)excluded.insert(route.frontier.id);
  const auto batch=shared_layer_->pct->frontiers(shared_layer_->current_version.load(),*base_,
      options_.observation_min_distance_,Point{{std::min(cfg_.local_search_radius,options_.pct_near_review_radius_),
          options_.pct_local_above_,options_.pct_local_below_}},deadline-began,std::nullopt,
      policy_.floor_height_?std::optional<XY>{{*policy_.floor_height_,options_.floor_height_tolerance_}}:std::nullopt,
      false,std::nullopt,limits,base_yaw_,false,
      std::vector<std::uint64_t>(excluded.begin(),excluded.end()),true);
  if(batch.valid) {
    for(const auto &cluster:batch.clusters) {
      const bool rejected=std::find(batch.no_view_clusters.begin(),batch.no_view_clusters.end(),cluster.id)!=batch.no_view_clusters.end() ||
          std::find(batch.observer_timeout_clusters.begin(),batch.observer_timeout_clusters.end(),cluster.id)!=batch.observer_timeout_clusters.end();
      if(rejected) {
        comparison.near_reviewed.insert(cluster.id);
        RCLCPP_INFO(logger_,"Near frontier probe cluster=%llu result=%s observations=0",
            static_cast<unsigned long long>(cluster.id),cluster.floor_failure.empty()?"observer_budget":cluster.floor_failure.c_str());
      }
      if(cluster.observations.empty() || comparison.near_reviewed.count(cluster.id))continue;
      if(wall_now()>=deadline)break;
      const auto before=comparison.routes.size();
      pct_round_deadline_=deadline;pct_round_exhausted_=false;
      const auto scope=policy_.pct_frontiers_.scope;policy_.pct_frontiers_.scope=batch.scope;
      std::string failure;
      prepare_route({cluster.frontier[0],cluster.frontier[1]}, {}, {}, "pct_frontier_review",0.,&cluster,
          std::nullopt,RecoveryRequest::position,false,std::nullopt,&failure,nullptr,nullptr,&comparison.routes,&comparison.targets);
      policy_.pct_frontiers_.scope=scope;
      for(auto i=before;i<comparison.routes.size();++i)comparison.routes[i].scope=batch.scope;
      comparison.near_reviewed.insert(cluster.id);
      RCLCPP_INFO(logger_,"Near frontier probe cluster=%llu result=%s observations=%zu new_routes=%zu",
          static_cast<unsigned long long>(cluster.id),failure.empty()?"route_checked":failure.c_str(),cluster.observations.size(),comparison.routes.size()-before);
      if(observation_task_)break;
    }
  }
  comparison.near_review_compute+=wall_now()-began;
  if(observation_task_)return false;
  if(batch.valid && !batch.query_pending && batch.clusters.empty())return stop("near_review_candidates_exhausted");
  if(comparison.near_review_compute>=options_.pct_near_review_budget_)return stop("near_review_compute_budget");
  if(wall_now()>=comparison.near_review_began+options_.pct_near_review_wait_budget_)return stop("near_review_wait_budget");
  if(comparison.near_reviewed.size()>=static_cast<std::size_t>(options_.pct_near_review_clusters_))return stop("near_review_cluster_limit");
  reason=batch.valid?"near_review_pending":"near_review_backend_pending";
  report("pct_local_search_pending",reason);return true;
}

ExplorationController::FrontierSelection ExplorationController::select_exploration_target(
    std::optional<XY> platform, FrontierMode mode, std::optional<double> minimum_frontier_height) {
  if(mode==FrontierMode::floor && options_.pct_distance_band_selection_)
    return select_distance_band_target(platform);
  static const std::unordered_map<Cell,int,CellHash> no_grid;
  static const std::vector<XY> no_obstacles;
  const bool cross_layer=mode==FrontierMode::cross_layer;
  const bool platform_observation=mode==FrontierMode::platform_observation;
  const char *policy=platform_observation?"pct_platform_observation":cross_layer?"pct_platform_frontier":
      mode==FrontierMode::floor_ascent?"pct_floor_ascent_frontier":
      policy_.pct_frontiers_.reviewing?"pct_frontier_review":
      policy_.pct_frontiers_.fast_floor?"pct_frontier_fast":"pct_frontier";
  std::string settled;
  std::set<std::uint64_t> unavailable;
  const auto in_height_range=[&](const PctFrontier &cluster) {
    return !minimum_frontier_height || cluster.frontier[2]>=*minimum_frontier_height;
  };
  for(const auto &cluster:floor_comparison_?std::vector<PctFrontier>{}:policy_.pct_frontiers_.clusters) {
    if(!cluster.attempt || !in_height_range(cluster))continue;
    const bool no_view=std::find(policy_.pct_frontiers_.no_view_clusters.begin(),
        policy_.pct_frontiers_.no_view_clusters.end(),cluster.id)!=policy_.pct_frontiers_.no_view_clusters.end();
    const bool timeout=std::find(policy_.pct_frontiers_.observer_timeout_clusters.begin(),
        policy_.pct_frontiers_.observer_timeout_clusters.end(),cluster.id)!=policy_.pct_frontiers_.observer_timeout_clusters.end();
    if(!no_view && !timeout)continue;
    unavailable.insert(cluster.id);
    // Ordinary selection has already admitted the actual start. An unsafe
    // candidate is a failed frontier attempt, not a reason to move that start.
    if(cross_layer && !cluster.unknown_blockers.empty())
      begin_blocker_recovery(cluster,cluster.unknown_blockers,cross_layer,cluster.attempt,policy,
                             std::nullopt,platform,true);
    const char *reason=timeout?"floor_observer_timeout":
        cluster.floor_failure.empty()?"floor_no_observation":cluster.floor_failure.c_str();
    if(settle_unavailable_floor_cluster(cluster.id,reason,cluster.first_rejected))settled=reason;
  }
  const double callback_began=wall_now();
  const bool resumed=mode==FrontierMode::floor && floor_comparison_.has_value();
  FloorComparison comparison=resumed?std::move(*floor_comparison_):FloorComparison{};
  floor_comparison_.reset();
  if(!resumed) {
    comparison.start=*base_;comparison.floor_number=policy_.floor_number_;
    comparison.began=callback_began;comparison.global=policy_.pct_global_fallback_;
  }
  comparison.unavailable.insert(unavailable.begin(),unavailable.end());
  auto &floor_routes=comparison.routes;
  auto &compared=comparison.compared;
  const double selection_deadline=std::min(callback_began+std::max(0.,options_.pct_round_budget_-comparison.compute),
      comparison.began+options_.pct_compare_wait_budget_);
  const double slice_deadline=std::min(selection_deadline,callback_began+options_.pct_query_budget_);
  std::string comparison_stop="candidates_exhausted";
  const XY actual_start{(*base_)[0],(*base_)[1]};
  const auto effort=[&](const FloorRoute &route) {
    return route_effort(route.plan,actual_start,route.gain,
                        options_.pct_detour_excess_);
  };
  const auto comparison_limit=[&] {
    const bool local_direct=std::any_of(floor_routes.begin(),floor_routes.end(),
        [](const auto &route){return route.direct && !route.plan.partial;});
    return static_cast<std::size_t>(local_direct?options_.pct_compare_clusters_:options_.pct_detour_compare_clusters_);
  };
  for(auto cluster:resumed?std::vector<PctFrontier>{}:policy_.pct_frontiers_.clusters) {
    if(!cluster.attempt || !in_height_range(cluster) || cluster.observations.empty() ||
       unavailable.count(cluster.id))continue;
    if(cross_layer || mode==FrontierMode::floor_ascent || platform_observation) {
      const auto poses=cluster.observations;
      const auto yaws=cluster.observation_yaws;
      const auto gains=cluster.observation_gains;
      const auto band_scores=cluster.observation_band_scores;
      cluster.observations.clear();
      cluster.observation_yaws.clear();
      cluster.observation_gains.clear();
      cluster.observation_band_scores.clear();
      for(std::size_t view=0;view<poses.size();++view) {
        if(policy_.observer_failed(poses[view],wall_now()))continue;
        cluster.observations.push_back(poses[view]);
        if(view<yaws.size())cluster.observation_yaws.push_back(yaws[view]);
        if(view<gains.size())cluster.observation_gains.push_back(gains[view]);
        if(view<band_scores.size())cluster.observation_band_scores.push_back(band_scores[view]);
      }
      if(cluster.observations.empty())continue;
    }
    if(mode==FrontierMode::floor) {
      if(compared.size()>=comparison_limit() ||
         (!compared.empty() && wall_now()>=selection_deadline))break;
      compared.insert(cluster.id);
    }
    ++last_candidate_goals_;
    const double started=wall_now();
    pct_round_deadline_=mode==FrontierMode::floor?selection_deadline:started+options_.pct_round_budget_;
    if(mode==FrontierMode::floor && cluster.attempt>1 && policy_.floor_review_started_) {
      const double budget=std::min(1.,options_.pct_floor_view_limits_.review_budget);
      pct_round_deadline_=std::min({pct_round_deadline_,started+budget-cluster.observer_ms/1000.,
          *policy_.floor_review_started_+options_.pct_floor_review_wait_budget_-policy_.floor_review_elapsed_});
      if(pct_round_deadline_<=started) {
        if(settle_unavailable_floor_cluster(cluster.id,"floor_route_timeout"))settled="floor_route_timeout";
        continue;
      }
    }
    pct_round_exhausted_=false;
    std::vector<PctUnknownBlocker> blockers;
    PctFrontier blocked;
    std::string failure;
    if(prepare_route({cluster.frontier[0],cluster.frontier[1]},no_grid,no_obstacles,
                      policy,0.,&cluster,
                      std::nullopt,RecoveryRequest::position,false,platform,&failure,&blockers,&blocked,
                      mode==FrontierMode::floor?&floor_routes:nullptr,
                      mode==FrontierMode::floor?&comparison.targets:nullptr)) {
      if(observation_task_)return FrontierSelection::dispatched;
      if(mode==FrontierMode::floor && !floor_routes.empty()) {
        continue;
      }
      if(mode==FrontierMode::floor)policy_.finish_floor_selection_wait(wall_now());
      policy_.pct_next_candidate_=0;
      policy_.pct_global_fallback_=false;
      policy_.pct_failed_local_rounds_=0;
      return FrontierSelection::dispatched;
    }
    if(mode==FrontierMode::floor && failure=="target_navigation_required")continue;
    if(failure.empty() || failure=="pct_unsafe_start" || failure=="pct_backend_unavailable" ||
       failure=="layer_map_version_changed" || failure=="layer_map_unavailable_or_changed" ||
       failure=="no_inflated_safe_layer_surface")
      {if(!floor_routes.empty())break;return FrontierSelection::pending;}
    if(failure=="stationary_view_no_longer_safe") {
      if(!floor_routes.empty())break;
      report("pct_local_search_pending","try_moving_observer_after_current_stance_rejection");
      return FrontierSelection::pending;
    }
    if(!platform_observation && failure=="pct_planning_timeout" && blockers.empty() && !blocked.observations.empty()) {
      if(!floor_routes.empty())break;
      navigation_goal_=NavigationGoal{blocked,policy,platform,{},wall_now()+.25};
      navigation_goal_->full_first=true;
      report("navigation_compute_retry","complete_route_budget");
      return FrontierSelection::pending;
    }
    if(cluster.direction_limited) {
      const bool timeout=failure=="pct_planning_timeout" || pct_round_exhausted_;
      const auto rejected=shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
          timeout?"floor_reject_view_timeout":"floor_reject_view",cluster.id,
          cluster.observations.front(),0.,0.,&blockers);
      if(rejected.ready) {
        if(!floor_routes.empty())break;
        report("pct_local_search_pending","try_remaining_observation_directions");
        return FrontierSelection::pending;
      }
    }
    if(cross_layer && !blockers.empty())
      begin_blocker_recovery(blocked,blockers,cross_layer,cluster.attempt,policy,std::nullopt,platform,true);
    const char *reason=failure=="pct_planning_timeout" || pct_round_exhausted_?
        "floor_route_timeout":"floor_no_route";
    if(settle_unavailable_floor_cluster(cluster.id,reason,cluster.observations.front(),
                                       1000.*(wall_now()-started)))settled=reason;
    // Other independent candidates in this batch still get their turn.
  }
  // Keep every feasible complete proposal while asking the query backend
  // for different physical tasks. Exhaust the local first pass before the
  // global first pass; neither comparison opens a second review round.
  const auto needs_comparison=[&] {
    return !floor_routes.empty() || !comparison.targets.empty();
  };
  bool &comparison_global=comparison.global;
  while(mode==FrontierMode::floor && !comparison.near_review && needs_comparison() &&
        compared.size()<comparison_limit() && wall_now()<selection_deadline) {
    const auto version=shared_layer_->current_version.load();
    auto limits=policy_.frontier_view_limits(options_.pct_floor_view_limits_,false,shared_layer_->max_step_height);
    limits.review_remaining=0.;
    std::vector<std::uint64_t> excluded(compared.begin(),compared.end());
    excluded.insert(excluded.end(),comparison.unavailable.begin(),comparison.unavailable.end());
    const auto batch=selection_phase(selection_timings_,"comparison_frontiers_ms",[&] {
      return shared_layer_->pct->frontiers(version,*base_,options_.observation_min_distance_,
        comparison_global?std::nullopt:
            std::optional<Point>{{cfg_.local_search_radius,options_.pct_local_above_,options_.pct_local_below_}},
        std::min(options_.pct_query_budget_,selection_deadline-wall_now()),std::nullopt,
        policy_.floor_height_?std::optional<XY>{{*policy_.floor_height_,options_.floor_height_tolerance_}}:std::nullopt,
        false,std::nullopt,limits,base_yaw_,false,excluded);
    });
    if(!batch.valid) {comparison_stop="backend_unavailable";break;}
    if(batch.reviewing) {comparison_stop="first_pass_exhausted";break;}
    comparison.unavailable.insert(batch.no_view_clusters.begin(),batch.no_view_clusters.end());
    comparison.unavailable.insert(batch.observer_timeout_clusters.begin(),batch.observer_timeout_clusters.end());
    bool new_cluster=false;
    for(const auto &cluster:batch.clusters) {
      if(compared.size()>=comparison_limit() ||
         wall_now()>=selection_deadline)break;
      if(compared.count(cluster.id) || unavailable.count(cluster.id) ||
         cluster.attempt!=1 || cluster.observations.empty())continue;
      new_cluster=true;
      compared.insert(cluster.id);++last_candidate_goals_;
      const auto before=floor_routes.size();
      pct_round_deadline_=selection_deadline;pct_round_exhausted_=false;
      std::string failure;
      const auto original_scope=policy_.pct_frontiers_.scope;
      policy_.pct_frontiers_.scope=batch.scope;
      prepare_route({cluster.frontier[0],cluster.frontier[1]},no_grid,no_obstacles,policy,0.,&cluster,
          std::nullopt,RecoveryRequest::position,false,platform,&failure,nullptr,nullptr,&floor_routes,&comparison.targets);
      policy_.pct_frontiers_.scope=original_scope;
      if(observation_task_)return FrontierSelection::dispatched;
      for(auto i=before;i<floor_routes.size();++i)floor_routes[i].scope=batch.scope;
    }
    if(!new_cluster) {
      if(!comparison_global && !batch.query_pending) {comparison_global=true;continue;}
      comparison_stop=batch.query_pending?"observer_search_pending":"candidates_exhausted";
      break;
    }
    if(wall_now()>=slice_deadline) {comparison_stop="comparison_slice_yield";break;}
  }
  if(mode==FrontierMode::floor && !comparison.near_review)comparison.compute+=wall_now()-callback_began;
  if(mode==FrontierMode::floor && !comparison.near_review && needs_comparison()) {
    if(compared.size()>=comparison_limit())comparison_stop="cluster_limit";
    else if(comparison.compute>=options_.pct_round_budget_)comparison_stop="compute_budget";
    else if(wall_now()>=comparison.began+options_.pct_compare_wait_budget_)comparison_stop="wall_wait_budget";
    else if(comparison_stop=="observer_search_pending" || comparison_stop=="comparison_slice_yield" ||
            comparison_stop=="backend_unavailable") {
      RCLCPP_INFO(logger_,"Floor comparison pending reason=%s clusters=%zu routes=%zu compute_ms=%.1f wait_ms=%.1f",
          comparison_stop.c_str(),compared.size(),floor_routes.size(),1000.*comparison.compute,
          1000.*(wall_now()-comparison.began));
      floor_comparison_=std::move(comparison);
      report("pct_local_search_pending","detour_comparison_continuation");
      return FrontierSelection::pending;
    }
  }
  if(mode==FrontierMode::floor && !floor_routes.empty()) {
    // Refresh the direct classification before deciding whether fallback needs review.
    for(auto &route:floor_routes) {
      route.plan.goal.layer_version=shared_layer_->current_version.load();route.direct=direct_floor_route(route.plan);
    }
    if(review_nearby_floor_routes(comparison,comparison_stop)) {
      floor_comparison_=std::move(comparison);return FrontierSelection::pending;
    }
    if(observation_task_)return FrontierSelection::dispatched;
  }
  if(!floor_routes.empty()) {
    for(auto &route:floor_routes) {
      // A comparison may span callbacks and map commits. Reclassify using
      // this actual origin and current evidence before applying priority.
      route.plan.goal.layer_version=shared_layer_->current_version.load();
      route.direct=direct_floor_route(route.plan);
      const auto cost=effort(route);
      RCLCPP_INFO(logger_,"Floor comparison candidate cluster=%llu stance=(%.3f,%.3f) length=%.3f direct=%.3f gain=%.1f partial=%s cells=%zu verified_direct=%s band_section=%.0f center_distance=%.3f",
          static_cast<unsigned long long>(route.frontier.id),route.plan.waypoints.back()[0],
          route.plan.waypoints.back()[1],cost.length,cost.direct,route.gain,route.plan.partial?"true":"false",
          route.frontier.cells,route.direct?"true":"false",
          route.band_score?(*route.band_score)[0]:-1.,route.band_score?(*route.band_score)[1]:-1.);
    }
    double nearest_direct=std::numeric_limits<double>::infinity();
    // Choose each band's best feasible stance before comparing physical tasks.
    // A conditional same-cluster comparator would violate strict ordering.
    std::map<std::uint64_t,BandRoutePriority> best_band;
    for(const auto &route:floor_routes)if(route.band_score) {
      const auto priority=band_route_priority(route.plan.partial,effort(route),*route.band_score);
      auto found=best_band.find(route.frontier.id);
      if(found==best_band.end() || priority<found->second)best_band[route.frontier.id]=priority;
    }
    const auto band_secondary=[&](const FloorRoute &route) {
      return route.band_score && band_route_priority(route.plan.partial,effort(route),*route.band_score)>
          best_band.at(route.frontier.id);
    };
    for(const auto &route:floor_routes)if(route.direct && !route.plan.partial && !band_secondary(route))
      nearest_direct=std::min(nearest_direct,effort(route).length);
    std::stable_sort(floor_routes.begin(),floor_routes.end(),[&](const auto &a,const auto &b) {
      if(band_secondary(a)!=band_secondary(b))return !band_secondary(a);
      return floor_route_priority(a.plan.partial,a.direct,a.frontier.cells,effort(a),nearest_direct,options_.pct_near_distance_band_)<
             floor_route_priority(b.plan.partial,b.direct,b.frontier.cells,effort(b),nearest_direct,options_.pct_near_distance_band_);
    });
    for(const auto &route:floor_routes) {
      if(!dispatch_floor_route(route))continue;
      const auto cost=effort(route);
      RCLCPP_INFO(logger_,"Floor comparison finished reason=%s clusters=%zu routes=%zu compute_ms=%.1f wait_ms=%.1f",
          comparison_stop.c_str(),compared.size(),floor_routes.size(),1000.*comparison.compute,
          1000.*(wall_now()-comparison.began));
      RCLCPP_INFO(logger_,"Floor route comparison clusters=%zu length=%.3f direct=%.3f ratio=%.3f excess=%.3f gain=%.1f detour=%s cells=%zu tier=%s nearest_direct=%.3f band_width=%.3f",
          compared.size(),cost.length,cost.direct,cost.ratio,cost.excess,route.gain,cost.detour?"true":"false",route.frontier.cells,route.direct?"near_direct_largest":"route_fallback",nearest_direct,options_.pct_near_distance_band_);
      policy_.finish_floor_selection_wait(wall_now());
      policy_.pct_next_candidate_=0;policy_.pct_global_fallback_=false;policy_.pct_failed_local_rounds_=0;
      return FrontierSelection::dispatched;
    }
    // Safe candidates existed. A staging rejection must not close this floor.
    return FrontierSelection::pending;
  }
  if(mode==FrontierMode::floor && !policy_.pct_frontiers_.query_pending && select_floor_target(comparison.targets))
    return FrontierSelection::dispatched;
  if(!settled.empty()) {
    report(mode==FrontierMode::floor?"pct_floor_frontier_settled":"pct_ascent_frontier_settled",settled);
    return FrontierSelection::pending;
  }
  if(policy_.pct_frontiers_.query_pending) {
    report(cross_layer?"cross_layer_waiting_for_forward_route":"pct_local_search_pending",
           "observer_query_budget");
    return FrontierSelection::pending;
  }
  if(cross_layer && pct_stair_search_pending_) {
    report("cross_layer_waiting_for_forward_route","candidate_search_pending");
    return FrontierSelection::pending;
  }
  if(cross_layer && !minimum_frontier_height && resume_pending_blocker_recovery())
    return FrontierSelection::recovery;
  return FrontierSelection::exhausted;
}

bool ExplorationController::select_floor_target(const std::vector<FloorComparison::Target> &targets) {
  if(targets.empty() || !base_ || navigation_goal_)return false;
  // Choose a destination, never a provisional trajectory. Within one
  // physical task retain its center-ranked observer; compare destinations
  // by straight-line prediction only when no complete route was accepted.
  std::map<std::uint64_t,const FloorComparison::Target*> preferred;
  const auto rank=[](const auto &t) {return t.frontier.observation_band_scores.empty()?
      std::array<double,2>{0.,0.}:t.frontier.observation_band_scores.front();};
  for(const auto &target:targets) {
    if(target.frontier.observations.empty())continue;
    auto found=preferred.find(target.frontier.id);
    if(found==preferred.end() || rank(target)<rank(*found->second))preferred[target.frontier.id]=&target;
  }
  std::vector<const FloorComparison::Target*> ordered;
  for(const auto &[id,target]:preferred)ordered.push_back(target);
  const auto distance=[&](const auto *t) {const auto &p=t->frontier.observations.front();
    return std::hypot(p[0]-(*base_)[0],p[1]-(*base_)[1]);};
  std::stable_sort(ordered.begin(),ordered.end(),[&](auto *a,auto *b) {
    return std::make_tuple(distance(a),-static_cast<double>(a->frontier.cells),a->frontier.id)<
           std::make_tuple(distance(b),-static_cast<double>(b->frontier.cells),b->frontier.id);
  });
  for(const auto *selected:ordered) {
    const auto &target=selected->frontier;auto endpoint=target.observations.front();
    if(!navigation_target_available(endpoint))continue;
    endpoint[2]+=options_.layer_body_height_;
    const auto checked=shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
        "floor_view_available",target.id,endpoint,
        target.observation_yaws.empty()?0.:target.observation_yaws.front());
    if(!checked.ready)continue;
    navigation_goal_=NavigationGoal{target,selected->policy,selected->platform,target.unknown_blockers,0.};
    navigation_goal_->full_first=true;
    policy_.finish_floor_selection_wait(wall_now());
    RCLCPP_INFO(logger_,"Target navigation selected cluster=%llu destination=(%.3f,%.3f,%.3f) reason=no_complete_observation_route",
        static_cast<unsigned long long>(target.id),endpoint[0],endpoint[1],endpoint[2]);
    report("navigation_target_selected","qualified_observer_uses_common_navigation");
    return true;
  }
  return false;
}

bool ExplorationController::run_home_mission(double current) {
  if(!mission_returning_)return false;
  if(mission_finished_) {report("mission_complete","explored_target_and_returned_home");return true;}
  if(mission_execution_failures_>=static_cast<unsigned>(options_.mission_execution_attempts_)) {
    report("return_home_failed",mission_execution_failure_);return true;
  }
  if(!base_ || !base_yaw_ || !layer_map_fresh() || current-base_wall_>options_.odom_timeout_) {
    report("return_home_waiting","fresh_map_and_pose");return true;
  }
  if(recovery_.blocker_recovery_) {run_blocker_recovery(current);return true;}
  const auto ground=cross_ground_pose();
  const auto &home=options_.mission_home_;
  if(std::hypot(ground[0]-home[0],ground[1]-home[1])<=options_.observation_goal_xy_tolerance_ &&
     std::abs(ground[2]-home[2])<=.08) {
    mission_finished_=true;
    RCLCPP_INFO(logger_,"Mission finished: target exploration complete and home reached (%.3f,%.3f,%.3f)",
                ground[0],ground[1],ground[2]);
    report("mission_complete","explored_target_and_returned_home");return true;
  }
  if(paused_ || !ready_ || options_.observation_only_ || output_.waypoint_subscribers()==0 ||
      current<mission_route_retry_at_) {report("return_home_waiting","route_retry_or_control");return true;}
  {
    LayerMapReadPhase lock(*shared_layer_);
    const auto version=shared_layer_->current_version.load();
    if(!shared_layer_->pct->start_ready(version,*base_)) {
      const auto check=shared_layer_->pct->point_check(version,*base_);
      begin_blocker_recovery({}, {}, false,0,"pct_home_start",check.reason);
      report("return_home_start_recovery",check.reason);return true;
    }
  }
  PctFrontier target;target.frontier=home;target.observations={home};
  policy_.cross_task_.clear();
  navigation_goal_=NavigationGoal{target,"pct_return_home",std::nullopt,{},0.};
  navigation_goal_->required=true;
  return run_navigation_goal(current)!=NavigationRun::idle;
}

PctObservation ExplorationController::navigation_dependency(const NavigationGoal &goal) {
  if(!shared_layer_ || !shared_layer_->pct || goal.target.observations.empty())return {};
  LayerMapReadPhase lock(*shared_layer_);
  auto target=goal.target.observations.front();target[2]+=options_.layer_body_height_;
  return shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
      "navigation_dependency",0,target,0.,0.,&goal.blockers);
}

ExplorationController::NavigationRun ExplorationController::defer_navigation_goal(const std::string &reason) {
  if(!navigation_goal_)return NavigationRun::idle;
  LayerMapReadPhase lock(*shared_layer_);
  if(navigation_goal_->policy=="pct_upward_support" && reason!="planning_compute_budget" && reason!="local_execution_wait" &&
     reason!="platform_handoff" && reason!="ascent_target_superseded") {
    auto endpoint=navigation_goal_->target.observations.front();endpoint[2]+=options_.layer_body_height_;
    shared_layer_->pct->observation_task(shared_layer_->current_version.load(),"support_recovery_defer",
        0,endpoint,0.,0.,&navigation_goal_->blockers);
  }
  const auto dependency=navigation_dependency(*navigation_goal_);
  navigation_goal_->wait_evidence=dependency.evidence;
  navigation_goal_->wait_pose=base_;
  navigation_goal_->wait_reason=reason;
  navigation_goal_->evidence_version=shared_layer_->current_version.load();
  navigation_goal_->retired=dependency.reason=="navigation_known_obstacle";
  if(reason=="planning_compute_budget" || reason=="local_execution_wait") {
    navigation_goal_->retired=false;
    navigation_goal_->retry_at=wall_now()+(reason=="local_execution_wait"?options_.cooldown_:5.);
  }
  if(navigation_goal_->required) {
    report("return_home_blocked",reason);return NavigationRun::active;
  }
  auto task=std::move(*navigation_goal_);navigation_goal_.reset();
  const auto &point=task.target.observations.front();
  deferred_navigation_goals_.erase(std::remove_if(deferred_navigation_goals_.begin(),
      deferred_navigation_goals_.end(),[&](const auto &old) {
        const auto &p=old.target.observations.front();
        return std::hypot(p[0]-point[0],p[1]-point[1])<.10 && std::abs(p[2]-point[2])<.05;
      }),deferred_navigation_goals_.end());
  const bool ascent=task.policy=="pct_upward_support" || task.policy=="pct_floor_ascent_frontier";
  const bool retired=task.retired;
  deferred_navigation_goals_.push_back(std::move(task));
  if(ascent) {
    policy_.cross_task_.defer(reason);
    policy_.cross_priority_pending_=true; // Give independent upward targets one bounded turn.
  }
  report(retired?"navigation_target_retired":"navigation_target_deferred",reason);
  return NavigationRun::yielded;
}

bool ExplorationController::note_navigation_recovery(bool useful,bool verify_requirement) {
  if(!navigation_goal_)return false;
  bool shared_exhausted=false;
  if(verify_requirement && navigation_goal_->policy=="pct_upward_support") {
    LayerMapReadPhase lock(*shared_layer_);
    auto endpoint=navigation_goal_->target.observations.front();endpoint[2]+=options_.layer_body_height_;
    const auto result=shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
        "support_recovery_note",0,endpoint,0.,0.,&navigation_goal_->blockers);
    useful=result.ready;
    shared_exhausted=result.reason=="support_gap_exhausted";
  }
  auto &count=navigation_goal_->no_progress_recoveries;
  count=useful?0:count+1;
  if(useful)navigation_goal_->no_progress_segments=0;
  return shared_exhausted || count>=2;
}

bool ExplorationController::navigation_ascent_superseded() {
  if(!navigation_goal_ || navigation_goal_->required || !base_ || active_ || path_processor_.active() ||
     paused_ || !ready_ || options_.observation_only_ ||
     (navigation_goal_->policy!="pct_upward_support" && navigation_goal_->policy!="pct_floor_ascent_frontier"))return false;
  LayerMapReadPhase lock(*shared_layer_);
  const auto version=shared_layer_->current_version.load();
  const auto support=shared_layer_->pct->point_check(version,*base_,false,std::nullopt,0.,false,std::nullopt,true);
  if(!support.ready || !support.ground_z ||
     *support.ground_z<=navigation_goal_->target.observations.front()[2]+.05)return false;
  const auto stop=shared_layer_->pct->observation_task(version,"navigation_arrival",0,*base_,0.,0.);
  if(!stop.ready)return false;
  const Point measured{(*base_)[0],(*base_)[1],*support.ground_z};
  if(policy_.cross_task_.deferred())policy_.cross_task_.resume();
  if(!policy_.cross_task_.engaged())
    policy_.cross_task_.start_from_support(measured,policy_.floor_height_.value_or(
        navigation_goal_->target.observations.front()[2]));
  else policy_.cross_task_.update(measured);
  if(recovery_.blocker_recovery_) {
    if(!recovery_.blocker_recovery_->navigation)return false;
    recovery_.save_attempts(*base_,std::move(recovery_.blocker_recovery_->planner));
    recovery_.blocker_recovery_.reset();
  }
  defer_navigation_goal("ascent_target_superseded");
  return true;
}

bool ExplorationController::navigation_target_available(const Point &ground) {
  for(auto i=deferred_navigation_goals_.begin();i!=deferred_navigation_goals_.end();++i) {
    const auto &p=i->target.observations.front();
    if(std::hypot(p[0]-ground[0],p[1]-ground[1])>=.10 || std::abs(p[2]-ground[2])>=.05)continue;
    if(i->policy=="pct_upward_support" && i->wait_reason!="planning_compute_budget" && i->wait_reason!="local_execution_wait") {
      auto endpoint=p;endpoint[2]+=options_.layer_body_height_;
      if(!shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
          "support_recovery_available",0,endpoint,0.,0.,&i->blockers).ready)return false;
    }
    if(i->wait_reason=="ascent_target_superseded" && cross_ground_pose()[2]>p[2]+.05)return false;
    if(i->wait_reason=="platform_handoff" && !policy_.floor_complete_)return false;
    if(i->wait_reason=="planning_compute_budget" || i->wait_reason=="local_execution_wait") {
      if(wall_now()<i->retry_at)return false;
      deferred_navigation_goals_.erase(i);return true;
    }
    const auto version=shared_layer_->current_version.load();
    if(i->evidence_version==version)return false;
    const auto changed=navigation_dependency(*i);
    i->evidence_version=version;
    if(i->retired && changed.reason=="navigation_known_obstacle") {
      i->wait_evidence=changed.evidence;return false;
    }
    if(!changed.evidence || changed.evidence==i->wait_evidence)return false;
    deferred_navigation_goals_.erase(i);
    return true;
  }
  return true;
}

bool ExplorationController::resume_deferred_navigation(double current) {
  if(!policy_.floor_complete_ || navigation_goal_)return false;
  for(std::size_t index=0;index<deferred_navigation_goals_.size();) {
    const auto &old=deferred_navigation_goals_[index];
    if(retire_platform_ascent(old.policy,old.required,old.wait_reason)) {
      RCLCPP_INFO(logger_,"Automatic ascent task retired policy=%s reason=platform_handoff_target_superseded floor=%zu target=(%.3f,%.3f,%.3f)",
          old.policy.c_str(),policy_.floor_number_,old.target.observations.front()[0],
          old.target.observations.front()[1],old.target.observations.front()[2]);
      deferred_navigation_goals_.erase(deferred_navigation_goals_.begin()+index);continue;
    }
    ++index;
    const bool timed_wait=old.wait_reason=="planning_compute_budget" || old.wait_reason=="local_execution_wait";
    if(timed_wait && current<old.retry_at)continue;
    if(old.policy=="pct_upward_support" && !timed_wait) {
      auto endpoint=old.target.observations.front();endpoint[2]+=options_.layer_body_height_;
      if(!shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
          "support_recovery_available",0,endpoint,0.,0.,&old.blockers).ready)continue;
    }
    if(old.wait_reason=="ascent_target_superseded" && cross_ground_pose()[2]>old.target.observations.front()[2]+.05)continue;
    if(old.target.id && shared_layer_->pct->committed_floor_task_resolved(old.target.id))continue;
    const auto changed=navigation_dependency(old);
    if(old.retired && changed.reason=="navigation_known_obstacle")continue;
    if(!timed_wait && old.wait_reason!="platform_handoff" && (!changed.evidence || changed.evidence==old.wait_evidence))continue;
    auto next=std::move(deferred_navigation_goals_[index-1]);
    deferred_navigation_goals_.erase(deferred_navigation_goals_.begin()+index-1);
    next.wait_evidence.reset();next.wait_pose.reset();next.wait_reason.clear();
    next.full_first=true;next.retry_at=current;next.no_progress_segments=0;next.no_progress_recoveries=0;
    next.compute_retries=0;
    navigation_goal_=std::move(next);
    if(policy_.cross_task_.deferred())policy_.cross_task_.resume();
    const auto result=run_navigation_goal(current);
    return result==NavigationRun::active || result==NavigationRun::finished;
  }
  return false;
}

bool ExplorationController::handoff_navigation_platform() {
  if(!options_.floor_exploration_ || !base_ || !ready_ || paused_ || observation_task_ || active_ ||
     path_processor_.active() || !layer_map_fresh() || wall_now()-base_wall_>options_.odom_timeout_ ||
     (navigation_goal_ && navigation_goal_->required))return false;
  // A replacement ascent/platform task cannot erase unfinished ordinary
  // exploration merely because its centre happens to lie on another tread.
  if(policy_.floor_height_ && !policy_.floor_complete_ &&
     policy_.floor_exploration_started_sim_ && !skipping_start_floor())return false;
  const bool has_automatic_ascent=navigation_goal_ &&
      (navigation_goal_->policy=="pct_upward_support" || navigation_goal_->policy=="pct_floor_ascent_frontier");
  if(!has_automatic_ascent && !(policy_.cross_task_.deferred() && !deferred_navigation_goals_.empty()))return false;
  LayerMapReadPhase lock(*shared_layer_);
  const auto version=shared_layer_->current_version.load();
  const auto platform=shared_layer_->pct->point_check(version,*base_,true);
  if(!platform.ready || !platform.ground_z ||
     (skipping_start_floor() && policy_.floor_height_ &&
      std::abs(*platform.ground_z-*policy_.floor_height_)<=options_.floor_height_tolerance_) ||
     (policy_.floor_complete_ && policy_.floor_height_ &&
      std::abs(*platform.ground_z-*policy_.floor_height_)<=options_.floor_height_tolerance_))return false;
  const auto parking=shared_layer_->pct->observation_task(version,"navigation_arrival",0,*base_,0.,0.);
  if(!parking.ready)return false;
  const auto work=shared_layer_->pct->observation_task(version,"floor_work_available",0,
      {(*base_)[0],(*base_)[1],*platform.ground_z},0.,options_.floor_height_tolerance_);
  if(!work.ready)return false;
  if(recovery_.blocker_recovery_) {
    if(!recovery_.blocker_recovery_->navigation)return false;
    recovery_.save_attempts(*base_,std::move(recovery_.blocker_recovery_->planner));
    recovery_.blocker_recovery_.reset();
  }
  if(navigation_goal_ && automatic_ascent(navigation_goal_->policy,navigation_goal_->required)) {
    RCLCPP_INFO(logger_,"Automatic ascent task retired policy=%s reason=verified_platform_handoff ground=%.3f target=(%.3f,%.3f,%.3f)",
        navigation_goal_->policy.c_str(),*platform.ground_z,navigation_goal_->target.observations.front()[0],
        navigation_goal_->target.observations.front()[1],navigation_goal_->target.observations.front()[2]);
    stair_route_progress_.erase(navigation_goal_->policy);navigation_goal_.reset();
  } else if(navigation_goal_)defer_navigation_goal("platform_handoff");
  // Automatic approach hints belong to the previous ascent search, regardless
  // of why an earlier attempt waited. New-platform exploration supersedes them;
  // explicit mission destinations retain their own lifetime.
  deferred_navigation_goals_.erase(std::remove_if(deferred_navigation_goals_.begin(),
      deferred_navigation_goals_.end(),[&](const auto &old) {
        if(!automatic_ascent(old.policy,old.required))return false;
        RCLCPP_INFO(logger_,"Automatic ascent task retired policy=%s reason=verified_platform_handoff_deferred previous_wait=%s",
            old.policy.c_str(),old.wait_reason.c_str());return true;
      }),deferred_navigation_goals_.end());
  stair_route_progress_.erase("pct_upward_support");
  stair_route_progress_.erase("pct_floor_ascent_frontier");
  refresh_exploration_height();
  policy_.cross_task_.leave_platform_candidate();
  policy_.cross_task_.exploring_platform(*platform.ground_z);
  policy_.cross_priority_pending_=false;
  policy_.floor_complete_=false;policy_.pct_global_fallback_=false;
  control_mode_=ExplorationMode::flat;
  report("navigation_platform_handoff","prefer_same_height_frontiers");
  return true;
}

ExplorationController::NavigationRun ExplorationController::run_navigation_goal(double current) {
  if(!navigation_goal_)return NavigationRun::idle;
  if(base_ && wall_now()-base_wall_<=options_.odom_timeout_ && layer_map_fresh() && navigation_ascent_superseded())
    return NavigationRun::yielded;
  if(recovery_.blocker_recovery_) {run_blocker_recovery(current);return NavigationRun::active;}
  auto &task=*navigation_goal_;
  if(!base_ || !base_yaw_ || current-base_wall_>options_.odom_timeout_ || !layer_map_fresh() ||
     paused_ || !ready_ || options_.observation_only_ || output_.waypoint_subscribers()==0 ||
     current<task.retry_at) {report("navigation_waiting","map_pose_control_or_retry");return NavigationRun::active;}
  if(task.target.id && shared_layer_->pct->committed_floor_task_resolved(task.target.id)) {
    navigation_goal_.reset();report("navigation_target_resolved");return NavigationRun::finished;
  }
  if(task.wait_evidence && task.wait_pose) {
    const auto dependency=navigation_dependency(task);
    if(!dependency.evidence || dependency.evidence==task.wait_evidence ||
       (task.retired && dependency.reason=="navigation_known_obstacle")) {
      if(!task.required)return defer_navigation_goal("no_verified_recovery_action");
      report("return_home_blocked","waiting_for_relevant_evidence");return NavigationRun::active;
    }
    task.wait_evidence.reset();task.wait_pose.reset();task.full_first=true;
  }
  const auto target=task.target;
  const auto policy=task.policy;
  const auto platform=task.platform;
  const auto previous_blockers=task.blockers;
  const auto version=shared_layer_->current_version.load();
  if(!shared_layer_->pct->start_ready(version,*base_)) {
    const auto check=shared_layer_->pct->point_check(version,*base_);
    begin_blocker_recovery({}, {}, false,0,"navigation_start",check.reason);
    recovery_.blocker_recovery_->navigation=true;
    report("navigation_start_recovery",check.reason);return NavigationRun::active;
  }
  // A safe segment may have been accepted before the final stance became
  // known unsafe. Keep that completed movement, then release the bad target
  // instead of repeatedly scanning its hard parking conflict.
  if(task.segment_start && !task.required &&
     navigation_dependency(task).reason=="navigation_known_obstacle")
    return defer_navigation_goal("navigation_target_known_unsafe");
  static const std::unordered_map<Cell,int,CellHash> no_grid;
  pct_round_deadline_=wall_now()+options_.pct_round_budget_;
  std::string failure;
  std::vector<PctUnknownBlocker> blockers;
  if(prepare_route({target.frontier[0],target.frontier[1]},no_grid,external_obstacles_,policy,0.,&target,
      std::nullopt,RecoveryRequest::position,false,platform,&failure,&blockers)) {
    report(selected_partial_?"navigation_segment_dispatched":
        policy=="pct_return_home"?"return_home_dispatched":"navigation_goal_dispatched");return NavigationRun::active;
  }
  if(failure=="target_segment_budget_exhausted" || failure=="observation_target_unqualified" ||
      terminal_partial_frontier_failure(failure))
    return defer_navigation_goal(failure);
  if(output_.recovery_goal_ready && output_.recovery_goal_ready() && !target.observations.empty()) {
    auto endpoint=target.observations.front();endpoint[2]+=options_.layer_body_height_;
    const auto parking=shared_layer_->pct->observation_task(version,"navigation_arrival",0,
        endpoint,0.,options_.observation_goal_xy_tolerance_);
    if(parking.ready) {
      begin_blocker_recovery(target,blockers,false,0,policy.c_str());
      if(delegate_local_recovery(current))return NavigationRun::active;
    }
  }
  if(failure=="pct_planning_timeout" && blockers.empty() && previous_blockers.empty()) {
    // Warm caches can make the same complete search fit the unchanged budget.
    // A timeout alone supplies neither a scan target nor unreachable evidence.
    auto &pending=*navigation_goal_;
    pending.full_first=++pending.compute_retries<2;
    pending.retry_at=current+.25;
    if(pending.compute_retries<=2) {
      report("navigation_compute_retry","complete_route_budget");return NavigationRun::active;
    }
    if(pending.required) {
      pending.retry_at=current+5.;pending.compute_retries=0;pending.full_first=true;
      report("return_home_waiting","planning_compute_budget");return NavigationRun::active;
    }
    return defer_navigation_goal("planning_compute_budget");
  }
  // A bounded full search may time out before reaching its missing edge.
  // Do not discard concrete blockers recorded by the preceding safe segment.
  if(blockers.empty()) {
    LayerMapReadPhase read(*shared_layer_);
    const auto current_version=shared_layer_->current_version.load();
    for(const auto &blocker:previous_blockers) {
      const auto &p=blocker.point;
      if(shared_layer_->pct->observation_task(current_version,"blocker_state",0,
          {p[0],p[1],p[2]+options_.layer_body_height_}).ready)blockers.push_back(blocker);
    }
  }
  if(navigation_goal_) {
    navigation_goal_->retry_at=current+2.;
    navigation_goal_->blockers=blockers;
    navigation_goal_->full_first=false;
  }
  if(failure=="arrival_obstacle_footprint" || failure=="arrival_unsafe_stop_area")
    return defer_navigation_goal(failure);
  if(!blockers.empty())begin_blocker_recovery(target,blockers,false,0,policy.c_str());
  else return defer_navigation_goal(failure);
  RCLCPP_WARN_THROTTLE(logger_,*clock_,5000,"Navigation target=(%.2f,%.2f,%.2f) pending: %s blockers=%zu",
      target.frontier[0],target.frontier[1],target.frontier[2],failure.c_str(),blockers.size());
  report("navigation_route_unavailable",failure);return NavigationRun::active;
}

void ExplorationController::run_pct_cycle(double current) {
  pct_stair_search_pending_=false;
  if(mission_returning_ && !active_ && !path_processor_.active() && !recovery_.blocker_recovery_ &&
     mission_execution_failures_>=static_cast<unsigned>(options_.mission_execution_attempts_)) {
    map_read_retry_=false;run_home_mission(current);return;
  }
  // Observation execution/pose handling must not wait behind an unrelated
  // height-review map read on this single-threaded control executor.
  if(handle_observation(current))return;
  if(pending_scan_stance_recovery_ && navigation_goal_ && !recovery_.blocker_recovery_) {
    BlockerRecovery task;task.goal=navigation_goal_->target;task.selection_policy=navigation_goal_->policy;
    task.platform=navigation_goal_->platform;task.blockers=navigation_goal_->blockers;
    task.navigation=task.unsafe_start=task.scan_stance_blocked=task.scan_managed=true;
    recovery_.blocker_recovery_=std::move(task);pending_scan_stance_recovery_=false;
  }
  if(recovery_.blocker_recovery_ && recovery_.blocker_recovery_->scan_managed) {
    if(active_)report("scan_escape_executing");
    else if(path_processor_.active())try_dispatch_route();
    else run_blocker_recovery(current);
    return;
  }
  LayerMapReadPhase ready_map(*shared_layer_,true);
  if(!ready_map.ready()) {
    map_read_retry_=true;
    selection_yielded_at_=wall_now();selection_resume_at_=selection_yielded_at_+.05;
    report("waiting_for_map_update",ready_map.failure());return;
  }
  map_read_retry_=false;
  if(pending_scan_failure_ && active_ && active_->stamp &&
     pending_scan_failure_->first==*active_->stamp) {
    const auto pending=*pending_scan_failure_;pending_scan_failure_.reset();
    handle_scan_failure(pending.first,pending.second);return;
  }
  if(base_ && current-base_wall_<=options_.odom_timeout_ && layer_map_fresh()) {
    LayerMapReadPhase lock(*shared_layer_);
    const auto review=shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
        "observe_height",0,*base_);
    height_review_status_=review.metadata;
    if(review.ready)RCLCPP_INFO(logger_,"New height evidence review: %s",review.metadata.c_str());
    policy_.cross_task_.update(cross_ground_pose());
  }
  // Route handoff does not select a target or read/revalidate a map. Keep
  // it independent of a concurrent map commit or visualization refresh.
  if(active_) {
    empty_since_.reset();
    report(active_->stamp?"waiting_for_scan_completion":"waiting_for_scan_forward");return;
  }
  if(path_processor_.active()) {
    if(!try_dispatch_route())report("pct_waiting_for_control");
    return;
  }
  if(pending_scan_stance_recovery_ && navigation_goal_ && !recovery_.blocker_recovery_) {
    const auto goal=navigation_goal_->target;
    const auto policy=navigation_goal_->policy;
    if(begin_blocker_recovery(goal,{},false,0,policy.c_str(),std::string("scan_start_blocked"))) {
      pending_scan_stance_recovery_=false;
      recovery_.blocker_recovery_->scan_stance_blocked=true;
      recovery_.blocker_recovery_->navigation=true;
      report("scan_stance_recovery","terrain_candidates_then_SCAN_exit_certificate");
    }
  }
  if(pending_scan_stance_recovery_ && !navigation_goal_)pending_scan_stance_recovery_=false;
  if(recovery_.blocker_recovery_ && recovery_.blocker_recovery_->scan_stance_blocked) {
    run_blocker_recovery(current);return;
  }
  if(handoff_navigation_platform())return;
  const auto navigation=run_navigation_goal(current);
  if(navigation==NavigationRun::active || navigation==NavigationRun::finished)return;
  if(run_home_mission(current))return;
  if(base_ && current-base_wall_<=options_.odom_timeout_ && layer_map_fresh() &&
     refresh_exploration_height()) {
    report("pct_height_band_changed","prefer_same_height_frontiers");
    return;
  }
  if(recovery_.stair_reposition_) {handle_stair_reposition(current);return;}
  if(recovery_.blocker_recovery_) {run_blocker_recovery(current);return;}
  if (!base_ || current-base_wall_>options_.odom_timeout_ || !layer_map_fresh() ||
      pct_cloud_wall_==0.0 || current-pct_cloud_wall_>options_.cloud_timeout_) {
    empty_since_.reset();report("waiting_for_pct_data");return;
  }
  selection_cycle_started_=wall_now();
  selection_timings_.clear();
  LayerMapReadPhase decision_lock(*shared_layer_);
  selection_timings_["read_prepare_ms"]=1000.*(wall_now()-selection_cycle_started_);
  selection_timings_["read_wait_ms"]=shared_layer_->last_read_wait_ms.load();
  selection_timings_["read_commit_ms"]=shared_layer_->last_read_commit_ms.load();
  if (control_mode_==ExplorationMode::waiting_initial_data)
    control_mode_=ExplorationMode::flat;
  static const std::unordered_map<Cell,int,CellHash> no_grid;
  static const std::vector<XY> no_obstacles;
  const bool can_send=!options_.observation_only_ && !paused_ && ready_ &&
      output_.waypoint_subscribers()>0;
  const auto version=shared_layer_->current_version.load();
  PctFrontier blocked_goal;
  if(can_send && (policy_.cross_task_.engaged() || policy_.cross_task_.deferred()) &&
     policy_.cross_task_.phase()!="exploring_platform" && policy_.cross_priority_pending_) {
    const int limit=options_.pct_ascent_priority_round_limit_;
    policy_.cross_priority_pending_=false;
    if(policy_.cross_priority_rounds_<limit) {
      const int round=++policy_.cross_priority_rounds_;
      dispatch_ascent_targets(can_send,"cross_layer_waiting_for_forward_route");
      const bool owns_action=active_ || path_processor_.active() || observation_task_ ||
          recovery_.blocker_recovery_ || recovery_.stair_reposition_ || navigation_goal_;
      const bool pending=policy_.pct_frontiers_.query_pending || pct_stair_search_pending_;
      const bool yield_floor=!owns_action && round>=limit;
      RCLCPP_INFO(logger_,"Ascent priority round=%d/%d height_band=%zu query_pending=%s "
          "support_pending=%s slice_pending=%s action=%s outcome=%s",
          round,limit,policy_.floor_number_,policy_.pct_frontiers_.query_pending?"true":"false",
          policy_.pct_frontiers_.support_query_pending?"true":"false",
          pct_stair_search_pending_?"true":"false",owns_action?"true":"false",
          owns_action?"action_started":yield_floor?"yield_floor_round_limit":
          pending?"search_pending":"search_exhausted");
      if(owns_action)return; // Never overlap ordinary selection with owned motion/observation.
      policy_.cross_priority_pending_=pending && !yield_floor;
      if(!yield_floor)return;
    }
    // A pending query is not a physical reason to stay idle. Keep its cursors
    // and cross-layer context, but let the same callback start floor selection.
    // Map commits and another pending flag cannot replenish this height's quota.
    report("pct_ascent_priority_yield","round_limit_prefer_same_height_frontiers");
  }

  // Exhaust the current height band before selecting an upward target.
  if(policy_.floor_height_) {
    if(policy_.floor_complete_) {
      bool available=false;
      if(can_send && version!=policy_.floor_work_checked_version_) {
        LayerMapReadPhase lock(*shared_layer_);
        policy_.floor_work_checked_version_=shared_layer_->current_version.load();
        available=shared_layer_->pct->observation_task(policy_.floor_work_checked_version_,
            "floor_work_available",0,{(*base_)[0],(*base_)[1],*policy_.floor_height_},0.,
            options_.floor_height_tolerance_).ready;
      }
      if(!available) {
        if(options_.mission_return_home_ &&
           std::abs(*policy_.floor_height_-options_.mission_target_height_)<=options_.floor_height_tolerance_ &&
           std::abs(cross_ground_pose()[2]-options_.mission_target_height_)<=.05) {
          mission_exploration_finished_=true;mission_returning_=true;
          recovery_.reset();policy_.cross_task_.clear();
          RCLCPP_INFO(logger_,"Target height exploration settled; beginning verified return-home route");
          run_home_mission(current);return;
        }
        dispatch_ascent_targets(can_send);return;
      }
      policy_.floor_complete_=false;
      policy_.pct_global_fallback_=false;
      RCLCPP_INFO(logger_,"Height band %zu resumes ordinary exploration after local map changes",policy_.floor_number_);
    }
    if(skipping_start_floor()) {
      dispatch_ascent_targets(can_send);
      return;
    }
  }
  if(options_.floor_exploration_ && policy_.floor_height_ &&
     shared_layer_->last_integration_wall_seconds.load()<=policy_.pct_floor_wait_for_frame_after_) {
    report("pct_floor_waiting_for_observation_frame");return;
  }
  if(can_send && options_.floor_exploration_ && policy_.floor_height_ &&
     !policy_.floor_selection_wait_started_)
    policy_.floor_selection_wait_started_=selection_cycle_started_;
  if(can_send && options_.floor_exploration_ && policy_.floor_height_ &&
     !policy_.floor_exploration_started_sim_) {
    policy_.floor_exploration_started_sim_=clock_->now().seconds();
    policy_.floor_exploration_started_wall_=wall_now();
    report("pct_floor_exploration_started","ordinary_local_global_search");
  }
  if(floor_comparison_) {
    const auto &pending=*floor_comparison_;
    // Use the same motion boundary as distance-band re-anchoring, rather
    // than discarding its cache at the legacy independent 10cm boundary.
    // Real movement starts fresh discovery, including newly nearby tasks.
    const double context_radius=pending.distance_bands?
        std::max({.01,shared_layer_->xy_resolution*.25,options_.observation_goal_xy_tolerance_}):.10;
    const bool same_context=pending.floor_number==policy_.floor_number_ &&
        xy_distance({pending.start[0],pending.start[1]},{(*base_)[0],(*base_)[1]})<=context_radius &&
        std::abs(pending.start[2]-(*base_)[2])<=.05;
    if(!same_context || !can_send)floor_comparison_.reset();
    else {
      if(!shared_layer_->pct->start_ready(version,*base_)) {
        floor_comparison_.reset();report("pct_unsafe_start","comparison_start_changed");return;
      }
      select_exploration_target(std::nullopt,FrontierMode::floor);return;
    }
  }
  auto view_limits=policy_.frontier_view_limits(options_.pct_floor_view_limits_,false,
                                              shared_layer_->max_step_height);
  if(options_.floor_exploration_ && policy_.floor_height_ &&
     options_.pct_floor_review_wait_budget_>0.) {
    const double elapsed=policy_.floor_review_elapsed_+(policy_.floor_review_started_?
        wall_now()-*policy_.floor_review_started_:0.);
    view_limits.review_remaining=can_send?std::max(0.,options_.pct_floor_review_wait_budget_-elapsed):0.;
  }
  const bool markers_already_dirty=pct_markers_dirty_;
  {
    // Same read-lock contract as native planning; no dense map copy.
    {
      LayerMapReadPhase lock(*shared_layer_);
      policy_.pct_frontiers_=selection_phase(selection_timings_,"frontiers_ms",[&] {
        return shared_layer_->pct->frontiers(shared_layer_->current_version.load(),*base_,
          options_.observation_min_distance_,
          policy_.pct_global_fallback_?std::nullopt:
              std::optional<Point>({cfg_.local_search_radius,options_.pct_local_above_,options_.pct_local_below_}),
          options_.pct_query_budget_,std::nullopt,
          policy_.floor_height_?std::optional<XY>({*policy_.floor_height_,options_.floor_height_tolerance_}):std::nullopt,
          false,std::nullopt,
          policy_.floor_height_?std::optional{view_limits}:std::nullopt,
          base_yaw_);
      });
      for(const auto &[phase,elapsed]:policy_.pct_frontiers_.observer_phase_ms)
        selection_timings_[phase]+=elapsed;
    }
    pct_markers_dirty_=true;
  }
  if(view_limits.review_remaining && policy_.pct_frontiers_.reviewing && !policy_.floor_review_started_)
    policy_.floor_review_started_=selection_cycle_started_;
  layer_version_=policy_.pct_frontiers_.version;
  last_frontier_cells_=policy_.pct_frontiers_.frontier_cells;
  last_frontier_clusters_=policy_.pct_frontiers_.clusters.size();
  last_candidate_goals_=0;last_suppressed_goals_=0;
  if (!policy_.pct_frontiers_.valid) {
    empty_since_.reset();report("pct_frontier_unavailable","pct_backend_error");return;
  }
  if (!policy_.pct_frontiers_.known_surface_cells || !policy_.pct_frontiers_.safe_cells) {
    empty_since_.reset();
    report("pct_map_without_safe_surface");
    return;
  }
  // Unsafe/disconnected starts cannot prove that exploration is complete.
  bool start_ready=false;
  std::string start_error;
  {
    LayerMapReadPhase lock(*shared_layer_);
    start_ready=selection_phase(selection_timings_,"start_check_ms",[&] {
      return shared_layer_->pct->start_ready(shared_layer_->current_version.load(),*base_);
    });
    start_error=shared_layer_->pct->last_error();
  }
  if (!start_error.empty()) {
    policy_.pct_frontiers_.valid=false;policy_.pct_frontiers_.error=start_error;
    empty_since_.reset();report("pct_frontier_unavailable","pct_backend_error");return;
  }
  if (!start_ready) {
    empty_since_.reset();
    if(can_send) {
      const auto check=shared_layer_->pct->point_check(version,*base_);
      if(begin_blocker_recovery({},policy_.pct_frontiers_.unknown_blockers,false,0,"pct_frontier",check.reason))return;
    }
    report("pct_unsafe_start");return;
  }
  if(options_.floor_exploration_ && !policy_.floor_height_) {
    empty_since_.reset();
    report("pct_waiting_for_floor_height",ready_?policy_.floor_confirmation_reason_:"execution_not_ready");return;
  }
  if(options_.floor_exploration_) {
    if(!can_send) {
      policy_.finish_floor_selection_wait(wall_now());
      empty_since_.reset();
      report(options_.observation_only_?"pct_observing":paused_?"paused":"pct_waiting_for_control");return;
    }
    if(policy_.pct_frontiers_.scoped_frontier_cells) {
      policy_.floor_complete_=false;
      empty_since_.reset();
    } else if(!policy_.pct_global_fallback_) {
      policy_.schedule_global();
      report("pct_floor_local_empty","verify_current_floor_globally");return;
    } else if(!policy_.pct_frontiers_.query_pending && !policy_.pct_frontiers_.pending_review_clusters) {
      const char *waiting_state=policy_.floor_complete_?"pct_waiting_for_ascent":
          (policy_.pct_frontiers_.deferred_floor_frontier_cells?
           "pct_floor_handoff_with_deferred_frontiers":"pct_floor_complete");
      policy_.finish_floor_selection_wait(wall_now());
      RCLCPP_INFO(logger_,"Height band %zu selection summary: longest_wait_ms=%.1f failed_small_clusters=%zu "
          "failed_small_cells=%zu remaining_frontier_cells=%zu review_wait_ms=%.1f "
          "review_resolved_cells=%zu review_deferred_clusters=%zu missing_connection_clusters=%zu known_barriers=%zu",
          policy_.floor_number_,policy_.floor_longest_selection_wait_ms_,
          policy_.pct_frontiers_.small_skipped_clusters,policy_.pct_frontiers_.small_skipped_cells,
          policy_.pct_frontiers_.deferred_floor_frontier_cells,1000.*policy_.floor_review_elapsed_,
          policy_.floor_review_resolved_,policy_.pct_frontiers_.deferred_review_clusters,
          policy_.pct_frontiers_.missing_connection_clusters,policy_.floor_known_barriers_);
      policy_.floor_complete_=true;
      if(!policy_.floor_exploration_ended_sim_) {
        policy_.floor_exploration_ended_sim_=clock_->now().seconds();
        policy_.floor_exploration_ended_wall_=wall_now();
      }
      report(waiting_state,"current_floor_tasks_settled");return;
    }
  }
  if(options_.floor_exploration_ && policy_.floor_height_) {
    if(select_exploration_target(std::nullopt,FrontierMode::floor)==FrontierSelection::exhausted &&
       !policy_.pct_global_fallback_) {
      policy_.schedule_global();
      report("pct_local_exhausted","try_global_next_tick");
    }
    return;
  }
  if (!policy_.pct_frontiers_.frontier_cells) {
    if(policy_.cross_task_.engaged() || policy_.cross_task_.deferred()) {
      if(can_send && policy_.cross_task_.engaged() && !policy_.pct_frontiers_.query_pending)
        recover_blocked_ascent();
      else report("cross_layer_waiting_for_frontier");
      return;
    }
    if (!empty_since_) empty_since_=current;
    report(current-*empty_since_>=options_.no_frontier_hold_?"pct_region_complete":"pct_frontiers_empty_hold");
    return;
  }
  empty_since_.reset();
  auto ranked = policy_.rank_frontiers(current, cross_ground_pose(), base_yaw_,
                                        cfg_, options_.pct_direction_weight_);
  last_candidate_goals_ += ranked.considered;
  last_suppressed_goals_ += ranked.suppressed;
  const auto &candidates = ranked.candidates;
  if (candidates.empty()) {
    if(policy_.cross_task_.engaged()) {
      if(can_send && !policy_.pct_frontiers_.query_pending)recover_blocked_ascent();
      else report("cross_layer_waiting_for_forward_route");
      return;
    }
    if(policy_.pct_frontiers_.query_pending) {report("pct_local_search_pending","observer_query_budget");return;}
    if(!policy_.pct_global_fallback_) {
      const bool pending=std::any_of(policy_.pct_frontiers_.clusters.begin(),policy_.pct_frontiers_.clusters.end(),[&](const auto &c) {
        auto at=policy_.pct_timeout_pending_.find(c.id);
        if(at!=policy_.pct_timeout_pending_.end() && at->second>current)return true;
        // A cluster-level retry delay may end before its timed-out views'
        // cooldown. Those views still await retry, rather than proving that
        // the local frontier container has been exhausted.
        return std::any_of(c.observations.begin(),c.observations.end(),[&](const auto &point) {
          const auto view=policy_.pct_timed_out_observers_.find(point);
          return view!=policy_.pct_timed_out_observers_.end() && view->second>current;
        });
      });
      if(pending) {report("pct_local_search_pending","timeout_is_not_local_completion");return;}
      policy_.schedule_global();
      report("pct_local_exhausted","try_global_next_tick");return;
    }
    policy_.pct_global_fallback_=false;
    report(last_candidate_goals_?"pct_candidates_cooling_down":"pct_frontiers_without_new_observation");
    return;
  }
  if (!can_send) {
    report(options_.observation_only_?"pct_observing":paused_?"paused":"pct_waiting_for_control");return;
  }
  // Resume after the last attempted cluster across ticks. A slow set of
  // high-gain failures must not starve the rest of the candidate pool.
  std::size_t first=0;
  if(policy_.pct_next_candidate_) {
    auto at=std::find_if(candidates.begin(),candidates.end(),[&](const auto &c){return c.second.id==policy_.pct_next_candidate_;});
    if(at!=candidates.end())first=static_cast<std::size_t>(at-candidates.begin());
  }
  pct_round_deadline_=wall_now()+options_.pct_round_budget_;pct_round_exhausted_=false;
  if(pct_observation_progress_.size()>4096)pct_observation_progress_.clear();
  const auto batch_count=std::min<std::size_t>(candidates.size(),4);
  for (std::size_t n=0;n<batch_count;++n) {
    const auto i=(first+n)%candidates.size();
    if(wall_now()>=pct_round_deadline_) {pct_round_exhausted_=true;break;}
    const auto &c=candidates[i].second;
    policy_.pct_next_candidate_=candidates[(i+1)%candidates.size()].second.id;
    std::vector<PctUnknownBlocker> blockers;
    const char *policy=policy_.pct_frontiers_.fast_floor?"pct_frontier_fast":
        policy_.pct_frontiers_.reviewing?"pct_frontier_review":"pct_frontier";
    std::string failure;
    if (prepare_route({c.frontier[0],c.frontier[1]},no_grid,no_obstacles,policy,candidates[i].first,&c,
                      std::nullopt,RecoveryRequest::position,false,std::nullopt,&failure,
                      policy_.cross_task_.engaged()?&policy_.pct_frontiers_.unknown_blockers:&blockers,&blocked_goal)) {
      policy_.pct_next_candidate_=0;policy_.pct_global_fallback_=false;
      policy_.pct_failed_local_rounds_=0;policy_.pct_local_failure_since_=0.;return;
    }
    if(failure=="pct_planning_timeout" && !blocked_goal.observations.empty() &&
       (policy_.cross_task_.engaged()?policy_.pct_frontiers_.unknown_blockers:blockers).empty()) {
      navigation_goal_=NavigationGoal{blocked_goal,policy,std::nullopt,{},current+.25};
      navigation_goal_->full_first=true;
      report("navigation_compute_retry","complete_route_budget");return;
    }
    if(!policy_.cross_task_.engaged() && (!blockers.empty() || !blocked_goal.observations.empty()) &&
       begin_blocker_recovery(blocked_goal,blockers,false,
           0,policy))return;
    if(!policy_.cross_task_.engaged())blocked_goal={};
    if(pct_round_exhausted_)break;
  }
  if(!policy_.cross_task_.engaged() && !policy_.pct_global_fallback_) {
    if(policy_.pct_failed_local_rounds_++==0)policy_.pct_local_failure_since_=current;
    if(policy_.pct_failed_local_rounds_>=4 && current-policy_.pct_local_failure_since_>=8.) {
      policy_.schedule_global();
      report("pct_local_deferred","local_planning_retry_limit");return;
    }
  }
  if(pct_round_exhausted_) {report("pct_planning_yield","candidate_round_budget");return;}
  if(policy_.pct_frontiers_.query_pending) {report("pct_local_search_pending","observer_query_budget");return;}
  if(policy_.cross_task_.engaged() &&
     (candidates.size()<=4 || !policy_.pct_frontiers_.unknown_blockers.empty())) {
    recover_blocked_ascent(blocked_goal);return;
  }
  report("pct_frontiers_unresolved","no_usable_pct_route");
}

}  // namespace legbot_exploration
