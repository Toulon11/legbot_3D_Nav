#include "exploration_controller.hpp"
#include "exploration_controller_util.hpp"
#include "legbot_exploration/frontier_approach.hpp"

namespace legbot_exploration {

ExplorationController::FrontierSelection ExplorationController::select_distance_band_target(
    std::optional<XY> platform) {
  const auto began=wall_now();
  const bool resumed=floor_comparison_ && floor_comparison_->distance_bands;
  FloorComparison state=resumed?std::move(*floor_comparison_):FloorComparison{};
  floor_comparison_.reset();
  if(!resumed) {
    state.start=*base_;state.floor_number=policy_.floor_number_;state.began=began;
    state.progress_at=began;
    state.distance_bands.emplace(options_.pct_near_distance_band_,options_.pct_route_length_tie_,
                                options_.observation_goal_xy_tolerance_);
    state.discovery_phase=policy_.pct_frontiers_.scope=="global"?1:0;
    shared_layer_->pct->observation_task(shared_layer_->current_version.load(),"floor_comparison_reset",0,*base_);
  }
  auto &bands=*state.distance_bands;
  if(resumed) {
    const auto refresh=shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
        "floor_comparison_refresh",0,*base_);
    bool reopened=false;
    for(auto cid:refresh.reopened_clusters) {
      const bool negative=state.discovery.reopen(cid);
      const bool deferred=state.deferred_observers.erase(cid)>0;
      if(!negative && !deferred)continue;
      reopened=true;
      RCLCPP_INFO(logger_,"Distance band observer reopened cluster=%llu reason=new_measured_support version=%zu",
          static_cast<unsigned long long>(cid),shared_layer_->current_version.load());
    }
    if(reopened) {
      // Retain safe cached routes, but give improved nearby evidence a fresh
      // discovery opportunity before promoting a detour in an expanded band.
      bands.restart_bands();state.discovery_phase=0;state.unseen_bound=0.;
      state.remaining_observer_bound=std::numeric_limits<double>::infinity();
      state.observer_refresh_pending=true;state.progress_at=wall_now();
    }
  }
  const XY actual_start{(*base_)[0],(*base_)[1]};
  if(resumed && std::hypot(state.start[0]-actual_start[0],state.start[1]-actual_start[1])>1e-4) {
    // Refresh distance bounds and cached path lengths after actual movement;
    // retain native paths and revalidate them before dispatch, not per band.
    for(std::size_t id=0;id<state.proposals.size();++id) {
      const auto &pose=state.proposals[id].frontier.observations.front();
      bands.relocate(id,std::hypot(pose[0]-actual_start[0],pose[1]-actual_start[1]));
      auto route=state.proposal_routes.find(id);
      if(route!=state.proposal_routes.end()) {
        const auto &cached=state.routes[route->second];
        bands.checked(id,route_effort(cached.plan,actual_start,cached.gain).length,cached.plan.partial);
      }
    }
    // Distances are refreshed above for safety, but stationary motion inside
    // the task's arrival tolerance does not invalidate search progress.
    if(std::hypot(state.start[0]-actual_start[0],state.start[1]-actual_start[1])>=
        std::max({.01,shared_layer_->xy_resolution*.25,options_.observation_goal_xy_tolerance_})) {
      RCLCPP_INFO(logger_,"Distance band reanchor reason=actual_movement distance=%.3f previous_band=%zu",
          std::hypot(state.start[0]-actual_start[0],state.start[1]-actual_start[1]),bands.band());
      bands.restart_bands();state.deferred_observers.clear();
      state.start=*base_;state.discovery_phase=0;state.unseen_bound=0.;
      state.remaining_observer_bound=std::numeric_limits<double>::infinity();
      state.progress_at=wall_now();
    }
  }
  const auto deadline=std::min({began+options_.pct_query_budget_,
      began+options_.pct_round_budget_,began+options_.pct_compare_wait_budget_});
  std::set<std::uint64_t> slice_compared;
  int slice_expansions=0;
  const auto ingest=[&](const PctFrontiers &batch) {
    if(!batch.valid)return;
    policy_.pct_frontiers_.observer_progress=batch.observer_progress;
    for(const auto &[cid,work]:batch.observer_work) {
      const auto old=state.observer_work.find(cid);
      if(old==state.observer_work.end() || old->second!=work) {
        state.observer_work[cid]=work;++state.observer_work_revision;
      }
    }
    for(auto cid:batch.deferred_observer_clusters)if(state.deferred_observers.insert(cid).second)
      RCLCPP_WARN(logger_,"Distance band observer deferred cluster=%llu phase=%d progress=%s",
          static_cast<unsigned long long>(cid),state.discovery_phase,batch.observer_progress.c_str());
    state.unseen_bound=batch.observer_bounds_valid?
        (batch.pending_observer_lower_bound?std::max(0.,*batch.pending_observer_lower_bound-
            options_.observation_goal_xy_tolerance_):std::numeric_limits<double>::infinity()):
        (batch.query_pending?0.:std::numeric_limits<double>::infinity());
    for(const auto &source:batch.clusters) {
      auto cluster=source;
      if(!cluster.attempt || state.unavailable.count(cluster.id))continue;
      if(!cluster.floor_failure.empty() && cluster.observations.empty()) {
        auto &unavailable=state.discovery.unavailable(state.discovery_phase);
        if(unavailable.insert(cluster.id).second) {
          settle_unavailable_floor_cluster(cluster.id,cluster.floor_failure.c_str(),cluster.first_rejected);
          // One bounded evidence record per cluster/scope, not one per pose.
          // Preserve why nearby clusters were absent when a detour won.
          std::ostringstream evidence;
          const auto xyz=[&](const Point &p) {evidence<<'['<<p[0]<<','<<p[1]<<','<<p[2]<<']';};
          evidence<<"{\"cluster\":"<<cluster.id<<",\"phase\":"<<state.discovery_phase
                  <<",\"version\":"<<batch.version<<",\"reason\":"<<json_string(cluster.floor_failure)
                  <<",\"frontier\":";xyz(cluster.frontier);
          evidence<<",\"first_rejected\":";
          if(cluster.first_rejected)xyz(*cluster.first_rejected);else evidence<<"null";
          evidence<<",\"unknown_blocker_count\":"<<cluster.unknown_blockers.size()<<",\"unknown_blockers\":[";
          for(std::size_t i=0;i<std::min<std::size_t>(3,cluster.unknown_blockers.size());++i) {
            if(i)evidence<<',';
            const auto &blocker=cluster.unknown_blockers[i];
            evidence<<"{\"point\":";xyz(blocker.point);
            evidence<<",\"slice\":"<<blocker.slice<<",\"version\":"<<blocker.version<<'}';
          }
          evidence<<"]}";
          RCLCPP_INFO(logger_,"Distance band observer rejection evidence=%s",evidence.str().c_str());
        }
        RCLCPP_INFO(logger_,"Distance band observer cluster=%llu phase=%d result=%s",
            static_cast<unsigned long long>(cluster.id),state.discovery_phase,cluster.floor_failure.c_str());
        continue;
      }
      if(cluster.observations.empty() || (state.compared.count(cluster.id) && !state.revisit.count(cluster.id)))continue;
      state.compared.insert(cluster.id);
      state.revisit.erase(cluster.id);
      for(std::size_t view=0;view<cluster.observations.size();++view) {
        if(std::any_of(state.proposals.begin(),state.proposals.end(),[&](const auto &p) {
              return p.frontier.id==cluster.id && p.frontier.observations.front()==cluster.observations[view];
            }))continue;
        auto candidate=cluster;
        candidate.observations={cluster.observations[view]};
        candidate.observation_yaws.clear();candidate.observation_gains.clear();
        candidate.observation_band_scores.clear();candidate.route_band_single_pose=true;
        if(view<cluster.observation_yaws.size())candidate.observation_yaws={cluster.observation_yaws[view]};
        if(view<cluster.observation_gains.size())candidate.observation_gains={cluster.observation_gains[view]};
        if(view<cluster.observation_band_scores.size())candidate.observation_band_scores={cluster.observation_band_scores[view]};
        const auto &pose=candidate.observations.front();
        const double predicted=std::hypot(pose[0]-actual_start[0],pose[1]-actual_start[1]);
        const auto id=state.proposals.size();
        // Pin this query's physical task before subsequent queries replace
        // its cursor. Python shares one attempt among all poses of a cluster.
        shared_layer_->pct->observation_task(batch.version,"floor_preview_attempt",cluster.id,
            {pose[0],pose[1],pose[2]+options_.layer_body_height_},
            candidate.observation_yaws.empty()?0.:candidate.observation_yaws.front());
        state.proposals.push_back({std::move(candidate),batch.scope});
        const auto center=view<cluster.observation_band_scores.size()?
            cluster.observation_band_scores[view]:std::array<double,2>{0.,static_cast<double>(view)};
        bands.offer(id,predicted,cluster.cells,cluster.id,center);
        RCLCPP_INFO(logger_,"Distance band candidate cluster=%llu proposal=%zu phase=%d predicted=%.3f band=%zu upper=%.3f cells=%zu",
            static_cast<unsigned long long>(cluster.id),id,state.discovery_phase,predicted,
            bands.band(),bands.upper(),cluster.cells);
      }
    }
  };
  if(!resumed)ingest(policy_.pct_frontiers_);
  std::string reason="comparison_slice_yield";
  std::optional<std::size_t> immediate;
  bool just_discovered=!resumed;
  // Cached detours may become acceptable after advancing the band or actual
  // start updates. Check BEFORE spending another query/planning work slice.
  if(options_.pct_distance_band_first_acceptable_ && !state.observer_refresh_pending)immediate=bands.first_acceptable();
  if(immediate)reason="first_acceptable_complete_route";
  while(!immediate && wall_now()<deadline) {
    if(options_.pct_distance_band_first_acceptable_ && !state.observer_refresh_pending && (immediate=bands.first_acceptable())) {
      reason="first_acceptable_complete_route";break;
    }
    const double unknown=state.discovery_phase<3?0.:state.remaining_observer_bound;
    if(!state.observer_refresh_pending && bands.converged(unknown)) {reason="band_heap_converged";break;}
    // Overlong routes remain cached while nearer candidates are checked.
    const double useful=bands.entries().empty()?std::numeric_limits<double>::infinity():bands.lower_upper();
    const auto sibling=options_.pct_distance_band_first_acceptable_ && state.station_cluster?
        bands.next(state.station_cluster):std::nullopt;
    const auto next=sibling?sibling:bands.next();
    const bool worthwhile=next.has_value();
    if(!state.observer_refresh_pending && worthwhile && (sibling || just_discovered || state.discovery_phase>=3 ||
        state.unseen_bound>=std::max(0.,bands.entries()[*next].predicted-options_.observation_goal_xy_tolerance_))) {
      const auto id=*next;
      const auto &proposal=state.proposals[id];
      const auto &cluster=proposal.frontier;
      if(options_.pct_distance_band_first_acceptable_)state.station_cluster=cluster.id;
      slice_compared.insert(cluster.id);
      const char *policy=cluster.attempt>1?"pct_frontier_review":
          policy_.pct_frontiers_.fast_floor?"pct_frontier_fast":"pct_frontier";
      pct_round_deadline_=deadline;pct_round_exhausted_=false;
      const auto before=state.routes.size();
      const auto scope=policy_.pct_frontiers_.scope;
      policy_.pct_frontiers_.scope=proposal.scope;
      std::string failure;
      ++last_candidate_goals_;
      prepare_route({cluster.frontier[0],cluster.frontier[1]}, {}, {},policy,0.,&cluster,
          std::nullopt,RecoveryRequest::position,false,platform,&failure,nullptr,nullptr,&state.routes,&state.targets);
      policy_.pct_frontiers_.scope=scope;
      if(observation_task_)return FrontierSelection::dispatched;
      std::optional<std::size_t> selected;
      for(auto at=before;at<state.routes.size();++at) {
        const auto &route=state.routes[at];
        if(!selected || std::make_tuple(route.plan.partial,route_effort(route.plan,actual_start,route.gain).length)<
            std::make_tuple(state.routes[*selected].plan.partial,
              route_effort(state.routes[*selected].plan,actual_start,state.routes[*selected].gain).length))selected=at;
      }
      if(selected) {
        state.station_cluster.reset();
        auto &route=state.routes[*selected];route.scope=proposal.scope;
        const auto effort=route_effort(route.plan,actual_start,route.gain,options_.pct_detour_excess_);
        bands.checked(id,effort.length,route.plan.partial);state.proposal_routes[id]=*selected;
        const auto &ground=cluster.observations.front();
        shared_layer_->pct->observation_task(shared_layer_->current_version.load(),"floor_compare_exclude",cluster.id,
            {ground[0],ground[1],ground[2]+options_.layer_body_height_});
        RCLCPP_INFO(logger_,"Distance band planned cluster=%llu proposal=%zu band=%zu predicted=%.3f length=%.3f upper=%.3f lower_upper=%.3f result=heap_cached partial=false",
            static_cast<unsigned long long>(cluster.id),id,bands.band(),bands.entries()[id].predicted,
            effort.length,bands.upper(),bands.lower_upper());
        // Do this in the SAME callback, even if planning just exhausted its
        // work budget. Discovery and per-band comparison are not safety gates.
        if(options_.pct_distance_band_first_acceptable_ && (immediate=bands.first_acceptable())) {
          reason="first_acceptable_complete_route";break;
        }
      } else if(failure=="floor_candidate_context_missing") {
        // Rebuild the comparison with fresh proposal scopes. Do not charge a
        // station failure or let a cached far route win after losing near ones.
        RCLCPP_INFO(logger_,"Distance band rediscovery: cluster=%llu proposal=%zu reason=%s",
            static_cast<unsigned long long>(cluster.id),id,failure.c_str());
        report("pct_local_search_pending","candidate_context_refresh");
        return FrontierSelection::pending;
      } else if(failure=="pct_unsafe_start" || failure=="no_inflated_safe_layer_surface") {
        report("pct_unsafe_start",failure);return FrontierSelection::pending;
      } else if(failure=="pct_planning_timeout" || failure=="planning_budget_exhausted" ||
                failure=="pct_backend_unavailable" || failure=="layer_map_version_changed" ||
                failure=="layer_map_unavailable_or_changed" || pct_round_exhausted_) {
        // Neither a deadline nor a stale read disproves a station/path. Keep
        // the proposal pending instead of charging a physical task failure.
        reason="planning_pending";break;
      } else {
        bands.checked(id,std::nullopt);
        RCLCPP_INFO(logger_,"Distance band rejected cluster=%llu proposal=%zu predicted=%.3f reason=%s",
            static_cast<unsigned long long>(cluster.id),id,bands.entries()[id].predicted,failure.c_str());
      }
      const bool outstanding=std::any_of(bands.entries().begin(),bands.entries().end(),[&](const auto &e) {
        return !e.checked && state.proposals[e.id].frontier.id==cluster.id;
      });
      const bool has_full=std::any_of(bands.entries().begin(),bands.entries().end(),[&](const auto &e) {
        return e.cluster==cluster.id && e.checked && e.length && !e.partial;
      });
      if(bands.cluster_resolved(cluster.id)) {
        // A batch may contain only one or two views. Once its preferred
        // reachable station is established, do not refill it to three or
        // expand this cluster while comparing other clusters' routes.
        state.revisit.erase(cluster.id);
        for(int phase=0;phase<3;++phase)state.discovery.unavailable(phase).insert(cluster.id);
        RCLCPP_INFO(logger_,"Distance band cluster complete cluster=%llu reason=preferred_full_route",
            static_cast<unsigned long long>(cluster.id));
      }
      if(!outstanding && !has_full && !state.unavailable.count(cluster.id)) {
        state.station_cluster.reset();
        state.revisit.insert(cluster.id);state.discovery_phase=0;state.unseen_bound=0.;
        state.remaining_observer_bound=std::numeric_limits<double>::infinity();
      }
      if(slice_compared.size()>=static_cast<std::size_t>(options_.pct_distance_band_max_clusters_)) {
        reason="cluster_budget_yield";break;
      }
      just_discovered=false;
      continue;
    }
    if(state.discovery_phase<3) {
      if(!std::isfinite(state.unseen_bound) || state.unseen_bound>=useful) {
        RCLCPP_INFO(logger_,"Distance band discovery phase=%d stopped=remaining_lower_bound bound=%.3f useful=%.3f",
            state.discovery_phase,state.unseen_bound,useful);
        state.remaining_observer_bound=std::min(state.remaining_observer_bound,state.unseen_bound);
        ++state.discovery_phase;state.unseen_bound=0.;just_discovered=false;continue;
      }
      const bool global=state.discovery_phase==1;
      const bool review=state.discovery_phase==2;
      auto limits=policy_.frontier_view_limits(options_.pct_floor_view_limits_,false,shared_layer_->max_step_height);
      limits.review_remaining=review?deadline-wall_now():0.;
      // Keep separate local/global/review cursors. Review may revisit a local
      // rejection once, but must then allow later clusters to be examined.
      auto excluded=state.discovery.exclusions(state.discovery_phase,state.compared,state.revisit);
      excluded.insert(state.unavailable.begin(),state.unavailable.end());
      // A backend-confirmed scheduling deferral applies to this comparison,
      // not just one local/global/review scope. A new comparison or genuine
      // relocation can revisit it; this is never a physical task failure.
      excluded.insert(state.deferred_observers.begin(),state.deferred_observers.end());
      auto batch=shared_layer_->pct->frontiers(shared_layer_->current_version.load(),*base_,
          options_.observation_min_distance_,global?std::nullopt:
              std::optional<Point>{{cfg_.local_search_radius,options_.pct_local_above_,options_.pct_local_below_}},
          std::max(1e-6,deadline-wall_now()),std::nullopt,
          policy_.floor_height_?std::optional<XY>{{*policy_.floor_height_,options_.floor_height_tolerance_}}:std::nullopt,
          false,std::nullopt,limits,base_yaw_,false,
          std::vector<std::uint64_t>(excluded.begin(),excluded.end()),review);
      if(!batch.valid) {reason="backend_pending";break;}
      ingest(batch);just_discovered=true;state.observer_refresh_pending=false;
      continue;
    }
    if(worthwhile) {just_discovered=true;continue;}
    const auto old=bands.band();
    if(bands.advance(unknown)) {
      RCLCPP_INFO(logger_,"Distance band expanded from=%zu to=%zu upper=%.3f retained_routes=%zu",
          old,bands.band(),bands.upper(),state.proposal_routes.size());
      state.discovery_phase=0;state.unseen_bound=0.;
      state.remaining_observer_bound=std::numeric_limits<double>::infinity();
      if(options_.pct_distance_band_first_acceptable_ && (immediate=bands.first_acceptable())) {
        reason="first_acceptable_complete_route";break;
      }
      if(++slice_expansions>=options_.pct_distance_band_max_expansions_) {
        reason="band_expansion_budget_yield";break;
      }
      continue;
    }
    reason=bands.exhausted(unknown)?"candidates_exhausted":"observer_pending";break;
  }
  state.compute+=wall_now()-began;
  const std::array<std::size_t,5> work{state.proposals.size(),state.proposal_routes.size(),
      static_cast<std::size_t>(std::count_if(bands.entries().begin(),bands.entries().end(),[](const auto &e){return e.checked;})),
      state.discovery.size(),state.observer_work_revision};
  if(work!=state.progress_state) {state.progress_state=work;state.progress_at=wall_now();}
  bool finished=immediate || reason=="band_heap_converged" || reason=="candidates_exhausted";
  if(!finished && wall_now()-state.progress_at>=options_.pct_distance_band_no_progress_timeout_) {
    // Advancing a scope alone is not real observer work. Do not award every
    // scope another full no-progress interval for the same stalled search.
    RCLCPP_WARN(logger_,"Distance band no progress: defer scope; phase=%d band=%zu proposals=%zu cached=%zu no_progress_ms=%.1f wait_ms=%.1f",
        state.discovery_phase,bands.band(),state.proposals.size(),state.proposal_routes.size(),
        1000.*(wall_now()-state.progress_at),1000.*(wall_now()-state.began));
    state.observer_scope_deferred=true;
    state.remaining_observer_bound=std::numeric_limits<double>::infinity();
    state.unseen_bound=0.;
    if(state.discovery_phase<3) {++state.discovery_phase;reason="observer_no_progress_scope_yield";}
    else {reason="candidates_exhausted";finished=true;}
  }
  if(!finished) {
    RCLCPP_INFO(logger_,"Distance band pending reason=%s band=%zu upper=%.3f clusters=%zu proposals=%zu cached=%zu unseen_bound=%.3f compute_ms=%.1f wait_ms=%.1f",
        reason.c_str(),bands.band(),bands.upper(),state.compared.size(),state.proposals.size(),
        state.proposal_routes.size(),state.unseen_bound,1000.*state.compute,1000.*(wall_now()-state.began));
    floor_comparison_=std::move(state);
    report("pct_local_search_pending","distance_band_continuation");return FrontierSelection::pending;
  }
  // An acceptable complete route can now dispatch without full discovery.
  // Work budgets alone still never promote an overlong or partial route.
  while(true) {
    auto best=options_.pct_distance_band_first_acceptable_?bands.first_acceptable():bands.best();
    if(!best)break;
    const auto id=*best;
    const auto found=state.proposal_routes.find(id);
    if(found==state.proposal_routes.end()) {bands.checked(id,std::nullopt);immediate.reset();continue;}
    auto route=state.routes[found->second];
    route.plan.goal.layer_version=shared_layer_->current_version.load();
    std::string rejection;
    if(dispatch_floor_route(route,&rejection)) {
      const auto effort=route_effort(route.plan,actual_start,route.gain,options_.pct_detour_excess_);
      const bool deferred=state.observer_scope_deferred || !state.deferred_observers.empty();
      RCLCPP_INFO(logger_,"Distance band selected reason=%s converged=%s cluster=%llu proposal=%zu predicted=%.3f length=%.3f cells=%zu band=%zu upper=%.3f partial=%s clusters=%zu cached=%zu compute_ms=%.1f wait_ms=%.1f",
          immediate?"first_acceptable_complete_route":deferred?"available_after_observer_defer":reason.c_str(),
          !deferred && reason=="band_heap_converged"?"true":"false",
          static_cast<unsigned long long>(route.frontier.id),id,bands.entries()[id].predicted,
          effort.length,route.frontier.cells,bands.band(),bands.upper(),route.plan.partial?"true":"false",
          state.compared.size(),state.proposal_routes.size(),1000.*state.compute,1000.*(wall_now()-state.began));
      policy_.finish_floor_selection_wait(wall_now());policy_.pct_next_candidate_=0;
      policy_.pct_global_fallback_=false;policy_.pct_failed_local_rounds_=0;
      return FrontierSelection::dispatched;
    }
    // Changed evidence invalidates this route/stance, not the whole cluster.
    // Repeating A* cannot make the same rejected connection safe. Persist the
    // station's existing physical-evidence witness so version-only updates do
    // not reselect it, while changed local geometry can reopen it normally.
    const bool geometry_unavailable=rejection.rfind("route_geometry:",0)==0;
    const bool station_unavailable=rejection=="failed_observation_station" ||
        rejection=="no_visible_frontier" || rejection=="frontier_resolved" ||
        rejection=="floor_candidate_context_missing" || rejection=="frontier_floor_changed";
    if(geometry_unavailable || station_unavailable) {
      // Replanning the identical destination cannot repair a failed view.
      // Spend this proposal and continue sibling stations/the other clusters.
      // Persistent physical evidence history remains owned by the map.
      bands.checked(id,std::nullopt);
      const auto &pose=route.frontier.observations.front();
      if(geometry_unavailable) {
        const std::vector<PctUnknownBlocker> origin{{*base_,0,shared_layer_->current_version.load()}};
        shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
            "floor_reject_route",route.frontier.id,
            {pose[0],pose[1],pose[2]+options_.layer_body_height_},0.,0.,&origin);
        RCLCPP_INFO(logger_,"Distance band cached route deferred cluster=%llu proposal=%zu reason=%s",
            static_cast<unsigned long long>(route.frontier.id),id,rejection.c_str());
      }
      shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
          "floor_compare_exclude",route.frontier.id,
          {pose[0],pose[1],pose[2]+options_.layer_body_height_},0.);
      RCLCPP_INFO(logger_,"Distance band cached station consumed cluster=%llu proposal=%zu reason=%s",
          static_cast<unsigned long long>(route.frontier.id),id,rejection.c_str());
    } else bands.retry(id);
    state.proposal_routes.erase(id);
    const auto cluster=state.proposals[id].frontier.id;
    state.revisit.insert(cluster);
    for(int phase=0;phase<3;++phase)state.discovery.unavailable(phase).erase(cluster);
    reason="cached_route_revalidation_failed";
    floor_comparison_=std::move(state);report("pct_local_search_pending",reason);
    return FrontierSelection::pending;
  }
  if(reason=="first_acceptable_complete_route") {
    // An inconsistent/invalidated cache cannot promote an overlong backup.
    floor_comparison_=std::move(state);
    report("pct_local_search_pending","acceptable_route_cache_refresh");
    return FrontierSelection::pending;
  }
  if(reason=="candidates_exhausted" && select_floor_target(state.targets))return FrontierSelection::dispatched;
  if(reason=="candidates_exhausted" &&
      (state.observer_scope_deferred || !state.deferred_observers.empty())) {
    // Scheduling deferral is not proof that this floor has been explored.
    // Backend cooldown/evidence witnesses retain the searches for reopening.
    report("pct_local_search_pending","observer_no_progress_deferred");
    return FrontierSelection::pending;
  }
  report("pct_local_search_pending",reason);
  return reason=="candidates_exhausted"?FrontierSelection::exhausted:FrontierSelection::pending;
}
}
