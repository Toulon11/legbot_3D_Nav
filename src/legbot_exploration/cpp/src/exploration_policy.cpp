#include "exploration_controller.hpp"
#include "exploration_controller_util.hpp"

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
  if(policy_.floor_height_ &&
     std::abs(height-*policy_.floor_height_)<=options_.floor_height_tolerance_+1e-7)return false;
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
    for(const auto &entry:ordered) {
      filtered.observations.push_back(c.observations[entry.second]);
      if(c.observation_yaws.size()==c.observations.size())
        filtered.observation_yaws.push_back(c.observation_yaws[entry.second]);
      if(c.observation_gains.size()==c.observations.size())
        filtered.observation_gains.push_back(c.observation_gains[entry.second]);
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
  const auto ascent_floor=current_pct_floor();
  auto ascent_frontiers=selection_phase(selection_timings_,"ascent_frontiers_ms",[&] {
    return shared_layer_->pct->frontiers(version,*base_,cross_layer_minimum_travel(),std::nullopt,
        options_.pct_query_budget_,std::nullopt,ascent_floor,false,std::nullopt,
        policy_.frontier_view_limits(options_.pct_floor_view_limits_,true,shared_layer_->max_step_height),
        base_yaw_,true);
  });
  if(!ascent_frontiers.valid) {
    report("pct_frontier_unavailable","pct_ascent_query");return;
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
  report(waiting_state,policy_.pct_frontiers_.query_pending || pct_stair_search_pending_?
      "candidate_search_pending":"no_safe_ascending_target");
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

ExplorationController::FrontierSelection ExplorationController::select_exploration_target(
    std::optional<XY> platform, FrontierMode mode, std::optional<double> minimum_frontier_height) {
  static const std::unordered_map<Cell,int,CellHash> no_grid;
  static const std::vector<XY> no_obstacles;
  const bool cross_layer=mode==FrontierMode::cross_layer;
  const char *policy=cross_layer?"pct_platform_frontier":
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
                        options_.pct_detour_ratio_,options_.pct_detour_excess_);
  };
  for(auto cluster:resumed?std::vector<PctFrontier>{}:policy_.pct_frontiers_.clusters) {
    if(!cluster.attempt || !in_height_range(cluster) || cluster.observations.empty() ||
       unavailable.count(cluster.id))continue;
    if(cross_layer || mode==FrontierMode::floor_ascent) {
      const auto poses=cluster.observations;
      const auto yaws=cluster.observation_yaws;
      const auto gains=cluster.observation_gains;
      cluster.observations.clear();
      cluster.observation_yaws.clear();
      cluster.observation_gains.clear();
      for(std::size_t view=0;view<poses.size();++view) {
        if(policy_.observer_failed(poses[view],wall_now()))continue;
        cluster.observations.push_back(poses[view]);
        if(view<yaws.size())cluster.observation_yaws.push_back(yaws[view]);
        if(view<gains.size())cluster.observation_gains.push_back(gains[view]);
      }
      if(cluster.observations.empty())continue;
    }
    if(mode==FrontierMode::floor) {
      if(compared.size()>=static_cast<std::size_t>(options_.pct_compare_clusters_) ||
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
    if(prepare_route({cluster.frontier[0],cluster.frontier[1]},no_grid,no_obstacles,policy,0.,&cluster,
                      std::nullopt,RecoveryRequest::position,false,platform,&failure,&blockers,&blocked,
                      mode==FrontierMode::floor?&floor_routes:nullptr)) {
      if(observation_task_)return FrontierSelection::dispatched;
      if(mode==FrontierMode::floor && !floor_routes.empty()) {
        if(std::any_of(floor_routes.begin(),floor_routes.end(),[&](const auto &route) {
             return !route.plan.partial && !effort(route).detour;
           }))break;
        continue;
      }
      if(mode==FrontierMode::floor)policy_.finish_floor_selection_wait(wall_now());
      policy_.pct_next_candidate_=0;
      policy_.pct_global_fallback_=false;
      policy_.pct_failed_local_rounds_=0;
      return FrontierSelection::dispatched;
    }
    if(failure.empty() || failure=="pct_unsafe_start" || failure=="pct_backend_unavailable" ||
       failure=="layer_map_version_changed" || failure=="layer_map_unavailable_or_changed" ||
       failure=="no_inflated_safe_layer_surface")
      {if(!floor_routes.empty())break;return FrontierSelection::pending;}
    if(failure=="stationary_view_no_longer_safe") {
      if(!floor_routes.empty())break;
      report("pct_local_search_pending","try_moving_observer_after_current_stance_rejection");
      return FrontierSelection::pending;
    }
    if(failure=="pct_planning_timeout" && blockers.empty() && !blocked.observations.empty()) {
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
  const auto all_detours=[&] {
    return !floor_routes.empty() && std::all_of(floor_routes.begin(),floor_routes.end(),
        [&](const auto &route) {return route.plan.partial || effort(route).detour;});
  };
  bool &comparison_global=comparison.global;
  while(mode==FrontierMode::floor && all_detours() &&
        compared.size()<static_cast<std::size_t>(options_.pct_compare_clusters_) && wall_now()<selection_deadline) {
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
      if(compared.size()>=static_cast<std::size_t>(options_.pct_compare_clusters_) ||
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
          std::nullopt,RecoveryRequest::position,false,platform,&failure,nullptr,nullptr,&floor_routes);
      policy_.pct_frontiers_.scope=original_scope;
      if(observation_task_)return FrontierSelection::dispatched;
      for(auto i=before;i<floor_routes.size();++i)floor_routes[i].scope=batch.scope;
      if(!all_detours())break;
    }
    if(!new_cluster) {
      if(!comparison_global && !batch.query_pending) {comparison_global=true;continue;}
      comparison_stop=batch.query_pending?"observer_search_pending":"candidates_exhausted";
      break;
    }
    if(wall_now()>=slice_deadline) {comparison_stop="comparison_slice_yield";break;}
  }
  if(mode==FrontierMode::floor)comparison.compute+=wall_now()-callback_began;
  if(mode==FrontierMode::floor && all_detours()) {
    if(compared.size()>=static_cast<std::size_t>(options_.pct_compare_clusters_))comparison_stop="cluster_limit";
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
  } else if(!floor_routes.empty())comparison_stop="direct_complete_route";
  if(!floor_routes.empty()) {
    for(const auto &route:floor_routes) {
      const auto cost=effort(route);
      RCLCPP_INFO(logger_,"Floor comparison candidate cluster=%llu stance=(%.3f,%.3f) length=%.3f direct=%.3f gain=%.1f partial=%s",
          static_cast<unsigned long long>(route.frontier.id),route.plan.waypoints.back()[0],
          route.plan.waypoints.back()[1],cost.length,cost.direct,route.gain,route.plan.partial?"true":"false");
    }
    std::stable_sort(floor_routes.begin(),floor_routes.end(),[&](const auto &a,const auto &b) {
      if(a.plan.partial!=b.plan.partial)return !a.plan.partial;
      return effort(a).score<effort(b).score;
    });
    for(const auto &route:floor_routes) {
      if(!dispatch_floor_route(route))continue;
      const auto cost=effort(route);
      RCLCPP_INFO(logger_,"Floor comparison finished reason=%s clusters=%zu routes=%zu compute_ms=%.1f wait_ms=%.1f",
          comparison_stop.c_str(),compared.size(),floor_routes.size(),1000.*comparison.compute,
          1000.*(wall_now()-comparison.began));
      RCLCPP_INFO(logger_,"Floor route comparison clusters=%zu length=%.3f direct=%.3f ratio=%.3f excess=%.3f gain=%.1f detour=%s",
          compared.size(),cost.length,cost.direct,cost.ratio,cost.excess,route.gain,cost.detour?"true":"false");
      policy_.finish_floor_selection_wait(wall_now());
      policy_.pct_next_candidate_=0;policy_.pct_global_fallback_=false;policy_.pct_failed_local_rounds_=0;
      return FrontierSelection::dispatched;
    }
    // Safe candidates existed. A staging rejection must not close this floor.
    return FrontierSelection::pending;
  }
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

bool ExplorationController::run_home_mission(double current) {
  if(!mission_returning_)return false;
  if(mission_finished_) {report("mission_complete","explored_target_and_returned_home");return true;}
  if(!base_ || !base_yaw_ || !layer_map_fresh() || current-base_wall_>options_.odom_timeout_) {
    report("return_home_waiting","fresh_map_and_pose");return true;
  }
  if(recovery_.blocker_recovery_) {run_blocker_recovery(current);return true;}
  const auto ground=cross_ground_pose();
  const auto &home=options_.mission_home_;
  if(std::hypot(ground[0]-home[0],ground[1]-home[1])<=.20 && std::abs(ground[2]-home[2])<=.08) {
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
  if(navigation_goal_->policy=="pct_upward_support" && reason!="planning_compute_budget" &&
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
  if(reason=="planning_compute_budget") {
    navigation_goal_->retired=false;
    navigation_goal_->retry_at=wall_now()+5.;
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
    if(i->policy=="pct_upward_support" && i->wait_reason!="planning_compute_budget") {
      auto endpoint=p;endpoint[2]+=options_.layer_body_height_;
      if(!shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
          "support_recovery_available",0,endpoint,0.,0.,&i->blockers).ready)return false;
    }
    if(i->wait_reason=="ascent_target_superseded" && cross_ground_pose()[2]>p[2]+.05)return false;
    if(i->wait_reason=="platform_handoff" && !policy_.floor_complete_)return false;
    if(i->wait_reason=="planning_compute_budget") {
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
  for(std::size_t index=0;index<deferred_navigation_goals_.size();++index) {
    const auto &old=deferred_navigation_goals_[index];
    const bool compute_wait=old.wait_reason=="planning_compute_budget";
    if(compute_wait && current<old.retry_at)continue;
    if(old.policy=="pct_upward_support" && !compute_wait) {
      auto endpoint=old.target.observations.front();endpoint[2]+=options_.layer_body_height_;
      if(!shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
          "support_recovery_available",0,endpoint,0.,0.,&old.blockers).ready)continue;
    }
    if(old.wait_reason=="ascent_target_superseded" && cross_ground_pose()[2]>old.target.observations.front()[2]+.05)continue;
    if(old.target.id && shared_layer_->pct->committed_floor_task_resolved(old.target.id))continue;
    const auto changed=navigation_dependency(old);
    if(old.retired && changed.reason=="navigation_known_obstacle")continue;
    if(!compute_wait && old.wait_reason!="platform_handoff" && (!changed.evidence || changed.evidence==old.wait_evidence))continue;
    auto next=std::move(deferred_navigation_goals_[index]);
    deferred_navigation_goals_.erase(deferred_navigation_goals_.begin()+index);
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
  const bool automatic_ascent=navigation_goal_ &&
      (navigation_goal_->policy=="pct_upward_support" || navigation_goal_->policy=="pct_floor_ascent_frontier");
  if(!automatic_ascent && !(policy_.cross_task_.deferred() && !deferred_navigation_goals_.empty()))return false;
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
  if(navigation_goal_)defer_navigation_goal("platform_handoff");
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
  // Observation execution/pose handling must not wait behind an unrelated
  // height-review map read on this single-threaded control executor.
  if(handle_observation(current))return;
  LayerMapReadPhase ready_map(*shared_layer_,true);
  if(!ready_map.ready()) {
    map_read_retry_=true;
    selection_yielded_at_=wall_now();selection_resume_at_=selection_yielded_at_+.05;
    report("waiting_for_map_update");return;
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
    policy_.cross_priority_pending_=false;
    dispatch_ascent_targets(can_send,"cross_layer_waiting_for_forward_route");
    // Once a bounded ascent search is exhausted, ordinary same-height work
    // can proceed while the accepted cross-layer context remains available.
    if(!active_ && !path_processor_.active() && !observation_task_ && !recovery_.blocker_recovery_)
      policy_.cross_priority_pending_=policy_.pct_frontiers_.query_pending || pct_stair_search_pending_;
    return;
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
    const bool same_context=pending.floor_number==policy_.floor_number_ &&
        xy_distance({pending.start[0],pending.start[1]},{(*base_)[0],(*base_)[1]})<=.10 &&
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
