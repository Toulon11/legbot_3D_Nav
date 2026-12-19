#include "exploration_controller.hpp"
#include "exploration_controller_util.hpp"

namespace legbot_exploration {

void RecoveryController::reset() {
  stair_reposition_.reset();
  blocker_recovery_.reset();
  deferred_blocker_recovery_.reset();
  pending_blocker_recoveries_.clear();
}

void RecoveryController::restore_attempts(const std::optional<Point> &position, bool may_reuse, BlockerRecovery &task) {
  if (!deferred_blocker_recovery_) return;
  auto &[pose, planner] = *deferred_blocker_recovery_;
  if (may_reuse && position && std::abs((*position)[2] - pose[2]) <= .10 &&
      std::hypot((*position)[0] - pose[0], (*position)[1] - pose[1]) <= .60)
    task.planner = std::move(planner);
  deferred_blocker_recovery_.reset();
}

void RecoveryController::save_attempts(const Point &position, PctBlockerRecovery planner) {
  deferred_blocker_recovery_.emplace(position, std::move(planner));
}

bool RecoveryController::complete_motion(std::optional<Point> stop, double time, bool delegated) {
  if (!blocker_recovery_ || !blocker_recovery_->action) return false;
  if (delegated && blocker_recovery_->action->kind != PctRecoveryAction::Kind::delegate) return false;
  blocker_recovery_->stopped_pose = stop;
  blocker_recovery_->result_at = time;
  return true;
}

void RecoveryController::complete_scan(bool success) {
  if (!blocker_recovery_ || !blocker_recovery_->action ||
      blocker_recovery_->action->kind != PctRecoveryAction::Kind::scan) return;
  blocker_recovery_->action.reset();
  blocker_recovery_->replan = success;
}

std::optional<PctRecoveryAction> RecoveryController::next_action(
    const PlanningSnapshot &snapshot, std::uint64_t version, const Point &attitude,
    const PctRecoveryConstraints &constraints, bool can_move,
    const std::function<bool(const Point &)> &stance_clear,
    const std::vector<Point> &review, double stop_tolerance) {
  auto &task = *blocker_recovery_;
  auto &pct = *snapshot.shared_layer->pct;
  auto action=task.delegation_started?std::nullopt:
      task.planner.next(snapshot,version,attitude,task.blockers,constraints,can_move,stance_clear,review,stop_tolerance);
  if(!action && task.planner.pending())return std::nullopt;
  if(!action && !task.navigation && (!task.cross_layer || task.unsafe_start)) {
    auto goals=task.cross_layer?std::vector<Point>{}:task.goal.observations;
    for(auto &point:goals)point[2]+=snapshot.body_height;
    if(task.unsafe_start || task.cross_layer || task.goal.observations.empty()) {
      auto support_pose=snapshot.base;
      if(constraints.height_band)support_pose[2]=(*constraints.height_band)[0]+snapshot.body_height;
      auto alternatives=pct.recovery_targets(version,support_pose);
      for(auto &point:alternatives)point[2]+=snapshot.body_height;
      goals.insert(goals.end(),alternatives.begin(),alternatives.end());
    }
    action=task.planner.delegate(snapshot,version,constraints,goals,stop_tolerance,
                                !task.unsafe_start && !task.goal.observations.empty());
  }
  return action;
}

void ExplorationController::cancel_recovery_action() {
  if(active_ && active_->source_at_send=="recovery_local_goal" && active_->stamp) {
    if(output_.recovery_goal_cancel) {std_msgs::msg::String m;m.data=std::to_string(*active_->stamp);output_.recovery_goal_cancel(m);}return;
  }
  if (!active_ || !active_->stamp || (!active_->turn && !active_->reverse)) return;
  std_msgs::msg::String request;
  request.data = std::to_string(*active_->stamp);
  output_.recovery_cancel(request);
}

std::optional<std::uint64_t> ExplorationController::pct_recovery_evidence() {
  LayerMapReadPhase lock(*shared_layer_);
  const auto yaw=policy_.cross_task_.ascent_yaw();
  const Point forward{(*base_)[0]+1.5*std::cos(yaw),(*base_)[1]+1.5*std::sin(yaw),(*base_)[2]};
  return shared_layer_->pct->recovery_evidence(shared_layer_->current_version.load(),*base_,forward);
}

std::optional<std::uint64_t> ExplorationController::blocker_recovery_evidence(const BlockerRecovery &task) {
  LayerMapReadPhase lock(*shared_layer_);
  const auto version=shared_layer_->current_version.load();
  if(task.unsafe_start && !task.cross_layer && task.goal.observations.empty()) {
    // Repeated returns/Welford counts are not new exit opportunities. Keep
    // the rejected pose fixed until actual motion or support state changes.
    const Point anchor=task.retry_wait?task.retry_wait->pose:*base_;
    return shared_layer_->pct->observation_task(version,"navigation_dependency",0,anchor,0.,0.,
        &task.blockers).evidence;
  }
  Point low=*base_,high=*base_;
  const auto include=[&](const Point &point) {
    for(int i=0;i<2;++i) {low[i]=std::min(low[i],point[i]);high[i]=std::max(high[i],point[i]);}
  };
  include({(*base_)[0]+1.5*std::cos(policy_.cross_task_.ascent_yaw()),
           (*base_)[1]+1.5*std::sin(policy_.cross_task_.ascent_yaw()),(*base_)[2]});
  for(const auto &blocker:task.blockers)include(blocker.point);
  for(const auto &point:task.goal.observations)include(point);
  auto signature=shared_layer_->pct->recovery_evidence(version,low,high);
  // A descending segment can be blocked below the base's height band.
  // Include the actual missing supports, rather than only the current band.
  for(const auto &blocker:task.blockers) {
    Point point=blocker.point;point[2]+=options_.layer_body_height_;
    const auto relevant=shared_layer_->pct->recovery_evidence(version,point,point);
    if(!signature || !relevant)return std::nullopt;
    *signature^=*relevant+0x9e3779b97f4a7c15ULL+(*signature<<6)+(*signature>>2);
  }
  return signature;
}

void ExplorationController::defer_cross_layer(const std::string &reason) {
  policy_.cross_task_.defer(reason);
  if(base_ && layer_map_fresh()) {
    LayerMapReadPhase lock(*shared_layer_,true);
    policy_.cross_deferred_signature_.reset();
    policy_.cross_deferred_pose_=*base_;
    if(lock.ready()) {
      policy_.cross_deferred_signature_=pct_recovery_evidence();
      policy_.cross_deferred_scan_blocked_=scan_start_inflated(*base_,policy_.cross_task_.ascent_yaw());
    }
  }
  policy_.cross_deferred_feet_stable_=stable_four_foot_support(wall_now());
  policy_.cross_deferred_evidence_time_=shared_layer_->last_integration_wall_seconds.load();
  control_mode_=ExplorationMode::cross_layer;
}

void ExplorationController::block_stair_reposition(const std::string &reason) {
  const auto *frontier=recovery_.stair_reposition_?&recovery_.stair_reposition_->forward_goal:
      selected_pct_?&*selected_pct_:nullptr;
  if(frontier && frontier->attempt && base_) {
    LayerMapReadPhase lock(*shared_layer_,true);
    if(lock.ready()) {
      const auto version=shared_layer_->current_version.load();
      shared_layer_->pct->observation_task(version,"floor_execution_failed",frontier->id,*base_);
      shared_layer_->pct->observation_task(version,"cancel",frontier->id,*base_);
    }
  }
  recovery_.stair_reposition_.reset();
  active_.reset();
  reset_planned_route();
  defer_cross_layer(reason);
  report("cross_layer_deferred",reason);
}

void ExplorationController::await_stair_stop() {
  recovery_.stair_reposition_->stopped_at=wall_now();
  active_.reset();
  reset_planned_route();
  report("cross_layer_reposition_waiting_for_map",recovery_.stair_reposition_->failure);
}

bool ExplorationController::try_queue_stair_reposition(const std::string &reason) {
  if(!policy_.cross_task_.engaged() || policy_.cross_task_.rise()<policy_.cross_task_.minimum_rise*.5 ||
     active_->source_at_send!="layer" || !selected_pct_ || !base_ || !base_yaw_ ||
     paused_ || wall_now()-base_wall_>options_.odom_timeout_ ||
     xy_distance({(*base_)[0],(*base_)[1]},
                 {active_->pose_at_send[0],active_->pose_at_send[1]})>.05 ||
     std::abs((*base_)[2]-active_->pose_at_send[2])>policy_.cross_task_.height_slack)return false;
  const auto target_z=path_processor_.current_z();
  if(reason!="local_replan_exhausted" || !target_z ||
     *target_z-(*base_)[2]<=policy_.cross_task_.height_slack ||
     !planner_occupancy_fresh(wall_now()))return false;
  const double heading=std::atan2(active_->xy[1]-(*base_)[1],active_->xy[0]-(*base_)[0]);
  if(!scan_start_inflated(*base_,heading))return false;
  if(!policy_.cross_task_.begin_reposition(cross_ground_pose())) {
    block_stair_reposition("stair_reposition_already_attempted_or_off_route");
    return true;
  }
  auto candidate=*selected_pct_;
  const Point ground{active_->xy[0],active_->xy[1],*target_z-options_.layer_body_height_};
  candidate.observations={ground};
  candidate.observation_yaws={heading};
  recovery_.stair_reposition_=StairReposition{};
  recovery_.stair_reposition_->start=*base_;
  recovery_.stair_reposition_->forward_goal=std::move(candidate);
  recovery_.stair_reposition_->heading=heading;
  recovery_.stair_reposition_->tread_height=cross_ground_pose()[2];
  recovery_.stair_reposition_->queued_at=wall_now();
  active_.reset();
  reset_planned_route();
  report("cross_layer_reposition_pending","scan_start_inflated");
  return true;
}

void ExplorationController::handle_stair_reposition(double current) {
  auto &task=*recovery_.stair_reposition_;
  if(paused_ || !ready_ || options_.observation_only_)return;
  const bool blocked=task.stage==StairReposition::Stage::blocked;
  const double wait_since=task.stopped_at.value_or(task.queued_at);
  const double step_limit=std::min(.16,shared_layer_->max_step_height);
  const bool feet_settled=!options_.floor_exploration_ ||
      (stable_four_foot_support(current) && (!task.stopped_at || foot_sample_wall_>wait_since));
  if(!base_ || !base_yaw_ || current-base_wall_>options_.odom_timeout_ ||
     current-yaw_wall_>options_.odom_timeout_ || !layer_map_fresh() ||
     !planner_occupancy_fresh(current) ||
     (!task.stopped_at && (raw_occupancy_wall_<=0. || current-raw_occupancy_wall_>options_.occupancy_timeout_)) ||
     (task.stopped_at && (occupancy_wall_<=wait_since || base_wall_<=wait_since ||
        shared_layer_->last_integration_wall_seconds.load()<=wait_since))) {
    if(!blocked && current-wait_since>5.)block_stair_reposition("stair_reposition_map_or_pose_timeout");
    else report("cross_layer_reposition_waiting_for_map");
    return;
  }
  if(!feet_settled || (task.stopped_at && (!base_quiet_since_ ||
     current-std::max(*base_quiet_since_,wait_since)<.30))) {
    if(!blocked && current-wait_since>5.)block_stair_reposition("stair_reposition_feet_not_stable_on_tread");
    else report("cross_layer_reposition_waiting_for_stable_feet");
    return;
  }
  static const std::unordered_map<Cell,int,CellHash> no_grid;
  LayerMapReadPhase decision_lock(*shared_layer_);
  const auto version=shared_layer_->current_version.load();
  const auto &forward=task.forward_goal.observations.front();
  const auto inflated_at=[&](const Point &p,double heading){return scan_start_inflated(p,heading);};
  const auto repositions=[&](bool reverse) {
    return stair_recovery_repositions(*shared_layer_->pct,version,*base_,forward,
        *base_yaw_,policy_.cross_task_.ascent_yaw(),task.tread_height.value_or(cross_ground_pose()[2]),
        step_limit,reverse,inflated_at);
  };
  if(!task.stopped_at && task.stage==StairReposition::Stage::reverse) {
    if(output_.recovery_reverse_subscribers()==0 ||
       std::abs(std::remainder(*base_yaw_-task.heading,2*M_PI))>.5 ||
       xy_distance({(*base_)[0],(*base_)[1]},{task.start[0],task.start[1]})>.05) {
      block_stair_reposition("stair_reverse_executor_or_pose_unavailable");return;
    }
    std::string rejection="stair_reverse_stop_inflated";
    for(const auto &target:repositions(true)) {
      if(prepare_route(target,no_grid,external_obstacles_,"cross_layer_reverse",0.,nullptr,
                       std::nullopt,RecoveryRequest::reverse,true)) {
        task.action_start=*base_;
        task.action_target=target;
        task.action_yaw=*base_yaw_;
        task.tread_height=cross_ground_pose()[2];
        return;
      }
      rejection=recovery_.recovery_last_failure_;
    }
    block_stair_reposition(rejection);return;
  }
  const double heading=std::atan2(forward[1]-(*base_)[1],forward[0]-(*base_)[0]);
  if(task.tread_height && std::abs(cross_ground_pose()[2]-*task.tread_height)>step_limit+1e-7) {
    block_stair_reposition("stair_reposition_changed_tread");return;
  }
  if(task.stage==StairReposition::Stage::reverse || task.stage==StairReposition::Stage::shift) {
    const auto along=verified_short_recovery_stop(task.action_start,task.action_target,*base_,
        *base_yaw_-task.action_yaw,task.partial_reverse);
    if(!along) {
      block_stair_reposition("stair_reposition_stop_outside_verified_motion");return;
    }
    if(task.stage==StairReposition::Stage::reverse && *along<.16) {
      task.failure="stair_reposition_insufficient_progress";
      task.stage=StairReposition::Stage::review;
    }
  }
  const auto check=shared_layer_->pct->point_check(version,*base_);
  const bool safe=check.ready;
  const bool inflated=scan_start_inflated(*base_,heading);
  const auto shifted_pose=[&](double distance) {
    return Point{(*base_)[0]-distance*std::sin(policy_.cross_task_.ascent_yaw()),
                     (*base_)[1]+distance*std::cos(policy_.cross_task_.ascent_yaw()),(*base_)[2]};
  };
  const auto left=shifted_pose(.22),right=shifted_pose(-.22);
  const auto goal=Point{forward[0],forward[1],forward[2]+options_.layer_body_height_};
  const std::array<bool,5> clear{safe,!inflated,!scan_start_inflated(left,heading),
      !scan_start_inflated(right,heading),shared_layer_->pct->point_check(version,goal).ready};
  if(blocked) {
    bool improved=false;
    for(std::size_t i=0;i<clear.size();++i)improved|=clear[i] && !task.blocked_checks[i];
    const bool moved=xy_distance({(*base_)[0],(*base_)[1]},
                                 {task.blocked_pose[0],task.blocked_pose[1]})>=.10;
    if(!improved && !moved) {
      report("cross_layer_deferred",policy_.cross_task_.reason());return;
    }
  }
  std::vector<PctUnknownBlocker> replan_blockers;
  if(safe && !inflated && task.stage!=StairReposition::Stage::review) {
    policy_.cross_task_.finish_reposition(cross_ground_pose());
    auto candidate=task.forward_goal;
    for(const auto &view:policy_.pct_frontiers_.upward_support_targets) {
      if(view.ground[2]<=cross_ground_pose()[2]+policy_.cross_task_.height_slack ||
         !policy_.cross_task_.allows(view.ground) ||
         std::find(candidate.observations.begin(),candidate.observations.end(),view.ground)!=
             candidate.observations.end())continue;
      candidate.observations.push_back(view.ground);
      candidate.observation_yaws.push_back(view.yaw);
    }
    pct_observation_progress_.erase(candidate.id);
    pct_round_deadline_=wall_now()+options_.pct_round_budget_;
    task.stage=StairReposition::Stage::forward;
    task.action_start=*base_;
    const char *detail=task.shifted?"pct_stair_replan_after_shift":"pct_stair_replan_after_reverse";
    if(prepare_route({candidate.frontier[0],candidate.frontier[1]},no_grid,external_obstacles_,
                     detail,0.,&candidate,std::nullopt,RecoveryRequest::position,false,
                     std::nullopt,nullptr,&replan_blockers)) {
      if(task.partial_reverse) {
        task.partial_reverse=false;
        report("cross_layer_start_recovered","reverse_no_progress");
      }
      return;
    }
    task.failure="stair_replan_unavailable";
    task.stage=StairReposition::Stage::review;
  } else if(task.stage!=StairReposition::Stage::review && !blocked) {
    task.failure=inflated?"stair_reposition_stop_inflated":"stair_reposition_stop_unsafe:"+check.reason;
  }
  if(!task.shifted && output_.recovery_reverse_subscribers()>0 &&
     raw_occupancy_wall_>0. && current-raw_occupancy_wall_<=options_.occupancy_timeout_) {
    for(const auto &target:repositions(false)) {
      if(prepare_route(target,no_grid,external_obstacles_,"cross_layer_shift",0.,nullptr,
                       std::nullopt,RecoveryRequest::shift,true)) {
        task.action_start=*base_;
        task.action_target=target;
        task.action_yaw=*base_yaw_;
        task.stage=StairReposition::Stage::shift;
        task.shifted=true;
        task.partial_reverse=false;
        return;
      }
    }
  }
  if(safe && !inflated && options_.floor_exploration_) {
    const Point continuation{policy_.cross_task_.ascent_yaw(),policy_.cross_task_.highest_height()-policy_.cross_task_.height_slack,
                                 policy_.cross_task_.progress_slack};
    auto stairs=shared_layer_->pct->frontiers(version,*base_,cross_layer_minimum_travel(),
        Point{cfg_.local_search_radius,options_.pct_local_above_,options_.pct_local_below_},options_.pct_query_budget_,
        continuation,current_pct_floor(),true);
    stairs.unknown_blockers.insert(stairs.unknown_blockers.end(),replan_blockers.begin(),replan_blockers.end());
    if(!stairs.unknown_blockers.empty() || task.failure=="stair_replan_unavailable") {
      const auto forward_goal=task.forward_goal;
      policy_.cross_task_.finish_reposition(cross_ground_pose());
      recovery_.stair_reposition_.reset();
      policy_.pct_frontiers_.unknown_blockers=std::move(stairs.unknown_blockers);
      recover_blocked_ascent(forward_goal);
      return;
    }
  }
  task.stage=StairReposition::Stage::blocked;
  task.blocked_pose=*base_;
  task.blocked_checks=clear;
  defer_cross_layer(task.failure);
  report("cross_layer_deferred",task.failure);
}

bool ExplorationController::begin_blocker_recovery(const PctFrontier &goal,
    const std::vector<PctUnknownBlocker> &blockers,
    bool cross_layer,int floor_attempt,const char *policy,
    std::optional<std::string> start_failure,
    std::optional<XY> platform,bool enqueue) {
  if(blockers.empty() && goal.observations.empty() && !start_failure && !cross_layer)return false;
  BlockerRecovery task;
  task.goal=goal;
  if(goal.id && !goal.observations.empty()) {
    const auto cluster=std::find_if(policy_.pct_frontiers_.clusters.begin(),policy_.pct_frontiers_.clusters.end(),
                                   [&](const auto &c){return c.id==goal.id;});
    if(cluster!=policy_.pct_frontiers_.clusters.end()) {
      for(std::size_t i=0;i<cluster->observations.size();++i) {
        const auto &point=cluster->observations[i];
        if(std::find(task.goal.observations.begin(),task.goal.observations.end(),point)!=
           task.goal.observations.end())continue;
        task.goal.observation_yaws.resize(task.goal.observations.size(),base_yaw_.value_or(0.));
        task.goal.observations.push_back(point);
        task.goal.observation_yaws.push_back(i<cluster->observation_yaws.size()?
            cluster->observation_yaws[i]:base_yaw_.value_or(0.));
      }
    }
  }
  task.blockers=blockers;
  // Platform tasks use flat-floor recovery while the owning climb keeps
  // its platform state. Do not constrain a platform scan to the stair yaw.
  task.cross_layer=cross_layer && !platform;
  task.floor_attempt=floor_attempt;
  task.platform=platform;
  task.unsafe_start=start_failure.has_value();
  task.selection_policy=policy;
  // A measured upward hint can fail before any segment is accepted. Bind
  // its exact final stance now, so scans share the same parking predicate
  // and physical gap ledger as recovery after an executed segment.
  if(!navigation_goal_ && !goal.id && !goal.observations.empty() &&
     (std::string(policy)=="pct_upward_support" || std::string(policy)=="pct_ascent_blocker")) {
    auto target=goal;target.observations={goal.observations.front()};
    if(!target.observation_yaws.empty())target.observation_yaws.resize(1);
    navigation_goal_=NavigationGoal{target,"pct_upward_support",platform,blockers,0.};
    navigation_goal_->full_first=true;
  }
  task.navigation=navigation_goal_.has_value() || std::string(policy)=="pct_home_start";
  task.scan_managed=task.unsafe_start && (recovery_.startup_finished_ || task.cross_layer || task.navigation);
  task.floor_failure=blockers.empty()?"floor_disconnected":"floor_no_route";
  if(enqueue) {
    recovery_.postpone(std::move(task));
    return true;
  }
  if(task.cross_layer && base_) {
    for(const auto &old:recovery_.pending_blocker_recoveries_) {
      if(!old.retry_wait || old.blockers.empty() || old.blockers.size()!=task.blockers.size())continue;
      const bool same=std::all_of(task.blockers.begin(),task.blockers.end(),[&](const auto &b) {
        return std::any_of(old.blockers.begin(),old.blockers.end(),[&](const auto &previous) {
          return std::hypot(b.point[0]-previous.point[0],b.point[1]-previous.point[1])<.01 &&
              std::abs(b.point[2]-previous.point[2])<.05;
        });
      });
      const auto &wait=*old.retry_wait;
      if(same && std::hypot((*base_)[0]-wait.pose[0],(*base_)[1]-wait.pose[1])<.10 &&
         std::abs(cross_ground_pose()[2]-wait.support_height)<=.02 &&
         blocker_recovery_evidence(old)==wait.geometry)return false;
    }
  }
  recovery_.restore_attempts(base_, task.navigation || cross_layer || goal.observations.empty(), task);
  if(floor_attempt)
    shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
                                        "floor_recovery_attempt",goal.id,*base_);
  recovery_.blocker_recovery_=std::move(task);
  if(navigation_goal_)navigation_goal_->recovery_evidence=navigation_dependency(*navigation_goal_).evidence;
  if(navigation_goal_ && navigation_goal_->policy=="pct_upward_support") {
    auto endpoint=navigation_goal_->target.observations.front();endpoint[2]+=options_.layer_body_height_;
    const auto admission=shared_layer_->pct->observation_task(shared_layer_->current_version.load(),"support_recovery_begin",
        0,endpoint,0.,0.,&navigation_goal_->blockers);
    if(!admission.ready) {
      if(base_)recovery_.save_attempts(*base_,std::move(recovery_.blocker_recovery_->planner));
      recovery_.blocker_recovery_.reset();
      defer_navigation_goal("support_gap_exhausted");return true;
    }
  }
  report(cross_layer?"cross_layer_recovery":"pct_blocker_recovery",
      start_failure.value_or(blockers.empty()?
          (cross_layer?"no_forward_progress":"pct_route_disconnected"):"recorded_unknown_blocker"));
  return true;
}

bool ExplorationController::resume_pending_blocker_recovery() {
  const auto count=recovery_.pending_blocker_recoveries_.size();
  for(std::size_t i=0;i<count;++i) {
    auto task=recovery_.take_pending();
    if(!task)return false;
    if(task->retry_wait) {
      const auto &wait=*task->retry_wait;
      const bool moved=std::hypot((*base_)[0]-wait.pose[0],(*base_)[1]-wait.pose[1])>=.10 ||
          std::abs((*base_)[2]-wait.pose[2])>=.05;
      if(!moved && std::abs(cross_ground_pose()[2]-wait.support_height)<=.02 &&
         blocker_recovery_evidence(*task)==wait.geometry) {
        recovery_.postpone(std::move(*task));continue;
      }
    }
    recovery_.restore_attempts(base_,true,*task);
    if(task->cross_layer) {
      if(policy_.cross_task_.deferred())policy_.cross_task_.resume();
      control_mode_=ExplorationMode::cross_layer;
    }
    recovery_.blocker_recovery_=std::move(*task);
    report("cross_layer_recovery","independent_targets_exhausted");
    return true;
  }
  return false;
}

void ExplorationController::finish_blocker_recovery(const char *reason) {
  auto task=std::move(*recovery_.blocker_recovery_);
  recovery_.blocker_recovery_.reset();
  if(mission_returning_ && task.navigation && task.selection_policy=="pct_return_home") {
    // Backend recovery already exhausted its own three serialized rounds.
    // Never restart that budget under another parent navigation task ID.
    if(base_)recovery_.save_attempts(*base_,std::move(task.planner));
    mission_execution_failures_=static_cast<unsigned>(options_.mission_execution_attempts_);
    mission_execution_failure_=reason;navigation_goal_.reset();
    report("return_home_failed",reason);return;
  }
  if(task.navigation) {
    if(navigation_goal_)navigation_goal_->blockers=task.blockers;
    if(base_)recovery_.save_attempts(*base_,std::move(task.planner));
    if(navigation_goal_)navigation_goal_->retry_at=wall_now()+2.;
    if(navigation_goal_)defer_navigation_goal(reason);
    else report("return_home_blocked",reason);
    return;
  }
  if(task.floor_attempt) {
    const auto &goal=task.goal;
    settle_unavailable_floor_cluster(goal.id,task.floor_failure,goal.observations.empty()?
        std::nullopt:std::optional<Point>{goal.observations.front()});
    report("pct_floor_frontier_settled",task.floor_failure);
  } else if(task.cross_layer) {
    if(base_) {
      const auto version=shared_layer_->current_version.load();
      task.retry_wait=BlockerRecovery::RetryWait{*base_,blocker_recovery_evidence(task),
          shared_layer_->pct->recovery_evidence(version,
              Point{(*base_)[0]-.60,(*base_)[1]-.60,(*base_)[2]},
              Point{(*base_)[0]+.60,(*base_)[1]+.60,(*base_)[2]}),
          cross_ground_pose()[2],stable_four_foot_support(wall_now())};
      task.replan=true;
      recovery_.postpone(std::move(task));
    }
    if(resume_pending_blocker_recovery())return;
    defer_cross_layer(reason);
    policy_.cross_deferred_checked_=true;
    report("cross_layer_deferred",reason);
  } else if(task.goal.observations.empty()) {
    if(base_)recovery_.save_attempts(*base_, std::move(task.planner));
    report("pct_unsafe_start",reason);
  } else {
    policy_.pct_cooldowns_.push_back({task.goal.frontier,wall_now()+options_.cooldown_});
    report("pct_blocker_recovery_exhausted",reason);
  }
}

void ExplorationController::run_blocker_recovery(double current) {
  using Kind=PctRecoveryAction::Kind;
  auto &task=*recovery_.blocker_recovery_;
  if(delegate_local_recovery(current))return;
  if(task.scan_managed) {run_scan_escape(current);return;}
  if(paused_ || options_.observation_only_ || !ready_ || !base_ || !base_yaw_ ||
     output_.waypoint_subscribers()==0 ||
     current-base_wall_>options_.odom_timeout_ || current-yaw_wall_>options_.odom_timeout_ || !layer_map_fresh()) {
    report("pct_blocker_recovery_waiting","map_pose_or_control");return;
  }
  // Active motion is already serialized by run_pct_cycle and the executor's
  // controlled-stop ownership. Requiring another whole-body gyro settling
  // interval here deadlocks otherwise stationary multilevel support.
  LayerMapReadPhase lock(*shared_layer_);
  auto &pct=*shared_layer_->pct;
  const auto version=shared_layer_->current_version.load();
  static const std::unordered_map<Cell,int,CellHash> no_grid;
  const auto snapshot=planning_snapshot(no_grid,external_obstacles_);
  const bool feet_stable=stable_four_foot_support(current);
  if(task.cross_layer)refresh_stair_heading(policy_.cross_task_.ascent_yaw());
  const Point ground=cross_ground_pose();
  // Fresh passive returns can repair the origin without any recovery action.
  // The same exit applies on stairs, including a stable multilevel stance.
  if(!task.action && task.unsafe_start && task.goal.observations.empty() && pct.start_ready(version,*base_)) {
    if(task.cross_layer)pct.observation_task(version,"refresh_ascent_search",0,*base_);
    recovery_.save_attempts(*base_,std::move(task.planner));
    recovery_.blocker_recovery_.reset();policy_.cross_priority_pending_=true;
    report("pct_blocker_start_recovered","fresh_measured_support");return;
  }
  if(!task.action && !task.blockers.empty()) {
    const auto before=task.blockers.size();
    task.blockers.erase(std::remove_if(task.blockers.begin(),task.blockers.end(),[&](const auto &blocker) {
      const auto &p=blocker.point;
      const auto state=pct.observation_task(version,"blocker_state",0,{p[0],p[1],p[2]+options_.layer_body_height_});
      return state.reason=="blocker_resolved" || state.reason=="blocker_known_obstacle";
    }),task.blockers.end());
    if(task.blockers.size()!=before) {
      RCLCPP_INFO(logger_,"Recovery blockers refreshed: %zu -> %zu",before,task.blockers.size());
      if(task.cross_layer) {
        policy_.pct_frontiers_.unknown_blockers=task.blockers;
        pct.observation_task(version,"refresh_ascent_search",0,*base_);
      }
      if(task.blockers.empty() && (!task.unsafe_start || pct.start_ready(version,*base_))) {
        // Empty review candidates do not prove that the original stopping
        // disk is usable. Reapply its exact arrival policy before reopening.
        PctObservation arrival;
        bool evidence_changed=false;
        if(task.navigation && navigation_goal_ && !navigation_goal_->target.observations.empty()) {
          const auto signature=navigation_dependency(*navigation_goal_).evidence;
          evidence_changed=signature && navigation_goal_->recovery_evidence &&
              signature!=navigation_goal_->recovery_evidence;
          const auto &goal=navigation_goal_->target;
          auto endpoint=goal.observations.front();endpoint[2]+=options_.layer_body_height_;
          const double heading=goal.observation_yaws.empty()?0.:goal.observation_yaws.front();
          const bool observation=navigation_goal_->policy!="pct_return_home" &&
              navigation_goal_->policy!="pct_upward_support";
          arrival=observation?pct.arrival_area(version,endpoint,options_.observation_goal_xy_tolerance_,heading):
              pct.observation_task(version,"navigation_arrival",0,endpoint,heading,
                                   options_.observation_goal_xy_tolerance_);
          navigation_goal_->blockers=arrival.unknown_blockers;
        } else arrival.ready=true;
        recovery_.save_attempts(*base_,std::move(task.planner));
        recovery_.blocker_recovery_.reset();
        if(navigation_goal_) {
          const bool exhausted=note_navigation_recovery(arrival.ready || evidence_changed,true);
          if(!arrival.ready && (exhausted || arrival.reason=="arrival_obstacle_footprint" ||
                               arrival.reason=="arrival_unsafe_stop_area")) {
            defer_navigation_goal(arrival.reason);return;
          }
          navigation_goal_->full_first=true;
          navigation_goal_->retry_at=current+.3;
        }
        policy_.cross_priority_pending_=true;
        report(arrival.ready?"pct_blockers_resolved":"pct_blocker_requirement_unmet",
               arrival.ready?"replan_from_actual_support":arrival.reason);return;
      }
    }
  }
  if(task.cross_layer)
    policy_.stair_scan_budget_.advance(ground,policy_.cross_task_.ascent_yaw(),.50,.16,.05);
  const auto nearby_evidence=[&](Point pose) {
    const Point upper{pose[0]+.60,pose[1]+.60,pose[2]};
    pose[0]-=.60;pose[1]-=.60;
    return pct.recovery_evidence(version,pose,upper);
  };
  if(task.retry_wait) {
    const auto &wait=*task.retry_wait;
    const bool moved=std::hypot((*base_)[0]-wait.pose[0],(*base_)[1]-wait.pose[1])>=.10 ||
        std::abs((*base_)[2]-wait.pose[2])>=.05;
    const bool support_changed=std::abs(ground[2]-wait.support_height)>.02;
    const bool contacts_changed=!task.cross_layer && !recovery_.startup_finished_ &&
        policy_.floor_number_==0 && feet_stable!=wait.stable_contacts;
    const bool scan_available=task.escape_reason=="scan_escape_service_unavailable" &&
        output_.scan_escape_ready && output_.scan_escape_ready();
    const bool exits_changed=!task.escape_reason.empty() && nearby_evidence(wait.pose)!=wait.nearby;
    if(!moved && !support_changed && !contacts_changed && !scan_available && !exits_changed &&
       blocker_recovery_evidence(task)==wait.geometry) {
      if(task.escape_reason.empty())report("pct_blocker_recovery_waiting","no_other_safe_delegate_goal");
      else report("scan_escape_waiting",task.escape_reason);
      return;
    }
    if(!task.cross_layer && task.unsafe_start && task.goal.observations.empty() &&
       pct.start_ready(version,*base_)) {
      recovery_.blocker_recovery_.reset();
      report("pct_blocker_start_recovered");return;
    }
    if(moved || support_changed || contacts_changed || nearby_evidence(wait.pose)!=wait.nearby)task.planner.retry_delegates();
    if(support_changed)
      RCLCPP_INFO(logger_,"Recovery support reference refreshed: %.3f -> %.3f m",wait.support_height,ground[2]);
    task.retry_wait.reset();
    task.escape_attempts=0;task.escape_tried.clear();
    if(task.cross_layer && !task.goal.observations.empty())task.replan=true;
  }
  if(!task.action && base_wall_<=task.result_at) {
    report("pct_blocker_recovery_waiting","fresh_pose_after_delegation_failure");return;
  }
  PctRecoveryConstraints constraints;
  const double step_limit=std::min(.16,shared_layer_->max_step_height);
  constraints.height_band=XY{ground[2],step_limit};
  if(task.navigation)constraints.height_band.reset();
  if(task.selection_policy=="pct_upward_support" || task.selection_policy=="pct_floor_ascent_frontier")
    constraints.minimum_stop_ground=ground[2]-.05;
  // Contact evidence authorizes only a local startup recovery; it never
  // fills the radar blind area or changes PCT support admission.
  if(feet_stable)constraints.contacts.assign(foot_contact_points_.begin(),foot_contact_points_.end());
  constraints.startup_blind=!recovery_.startup_finished_ && feet_stable && policy_.floor_number_==0 &&
      !task.cross_layer && !task.navigation && task.unsafe_start && task.goal.observations.empty() &&
      planner_occupancy_fresh(current) && raw_occupancy_wall_>0. &&
      current-raw_occupancy_wall_<=options_.occupancy_timeout_;
  if(task.cross_layer) {
    constraints.ascent=policy_.cross_task_.ascent_yaw();
    if(feet_stable)constraints.contacts.assign(foot_contact_points_.begin(),foot_contact_points_.end());
    constraints.permits_goal=[&](Point point) {
      point[2]-=options_.layer_body_height_;
      return policy_.cross_task_.allows_recovery(ground,point,step_limit);
    };
  }
  const bool stair_scan=task.cross_layer;
  if(stair_scan)constraints.permits_scan=[&](const Point &point) {
    return policy_.stair_scan_budget_.allows(point);
  };
  const auto start_scan=[&](const PctRecoveryAction &action,bool repositioned=false) {
    if(stair_scan && !policy_.stair_scan_budget_.reserve(action.gap,cross_ground_pose()))return;
    const std::vector<PctUnknownBlocker> targets{{action.gap,0,version}};
    const auto review=pct.observation_task(version,"begin_blocker_review",0,*base_,action.yaw,0.,&targets);
    if(!review.ready)return;
    pct.observation_task(version,"arm_blocker_review",0,*base_,action.yaw);
    ObservationTask observation;
    observation.began=current;
    observation.initialized=observation.support_scan=observation.targeted_blocker_scan=true;
    observation.cross_layer=task.cross_layer;
    observation.center=action.yaw;
    observation.headings={action.yaw};
    task.action=action;
    observation_task_=std::move(observation);
    if(task.cross_layer)policy_.cross_task_.begin_support_scan();
    const auto state=!task.cross_layer?"pct_blocker_scan":
        repositioned?"cross_layer_stair_gap_scan":"cross_layer_support_scan";
    const bool recorded=std::any_of(task.blockers.begin(),task.blockers.end(),
        [&](const auto &blocker){return blocker.point==action.gap;});
    report(state,recorded?"recorded_unknown_blocker":"review_next_tread");
  };
  if(task.action && task.stopped_pose) {
    if(shared_layer_->last_integration_wall_seconds.load()<=task.result_at || base_wall_<=task.result_at) {
      if(task.action->kind!=Kind::delegate && current-task.result_at>5.) {
        task.action.reset();task.stopped_pose.reset();
      } else report("pct_blocker_recovery_waiting","fresh_map_or_stable_feet");
      return;
    }
    const auto action=*task.action;
    const auto stop=action.kind==Kind::delegate?*task.stopped_pose:*base_;
    task.action.reset();task.stopped_pose.reset();
    if(action.kind==Kind::delegate) {
      const auto checked=pct.point_check(version,stop,false,std::nullopt,0.,false,task.motion_height_band);
      if(!checked.ready || !checked.ground_z ||
         std::hypot((*base_)[0]-stop[0],(*base_)[1]-stop[1])>options_.recovery_goal_xy_tolerance_ ||
         !pct.start_ready(version,*base_,task.motion_height_band) ||
         (!action.targeted && constraints.permits_goal && !constraints.permits_goal(stop))) {
        report("pct_delegate_stop_unverified","pct_unsafe_stop");return;
      }
      if(action.navigation_route && action.navigation_route->outcome==PctResult::Outcome::start_recovery) {
        recovery_.startup_finished_=true;
        recovery_.save_attempts(*base_,std::move(task.planner));
        recovery_.blocker_recovery_.reset();policy_.cross_priority_pending_=true;
        report("pct_blocker_start_recovered","verified_scan_startup_escape");return;
      }
      if(action.targeted) {
        if(task.cross_layer)policy_.cross_task_.finish_reposition(cross_ground_pose());
        const auto heading=task.planner.scan_heading(pct,version,*base_,base_attitude_,action.gap,
            task.blockers,options_.layer_body_height_,constraints);
        if(heading) {start_scan({Kind::scan,*base_,action.gap,*heading},true);return;}
        if(task.navigation && note_navigation_recovery(false)) {
          finish_blocker_recovery("navigation_recovery_no_progress");return;
        }
        task.replan=true;
      } else if(task.cross_layer) {
        policy_.cross_task_.finish_reposition(cross_ground_pose());
        policy_.cross_task_.observed();
        policy_.cross_priority_pending_=true;
      } else if(!task.goal.observations.empty()) {
        const auto &views=task.goal.observations;
        const auto selected=std::find_if(views.begin(),views.end(),[&](const auto &view) {
          return std::hypot(view[0]-action.position[0],view[1]-action.position[1])<1e-6 &&
              std::abs(view[2]+options_.layer_body_height_-action.position[2])<1e-6;
        });
        if(selected==views.end()) {
          finish_blocker_recovery("pct_blocker_delegation_reached");return;
        }
        ObservationTask observation;
        observation.frontier=task.goal;
        observation.began=current;
        observation.floor_attempt=task.floor_attempt;
        observation.fast_floor=task.selection_policy=="pct_frontier_fast";
        const auto index=static_cast<std::size_t>(selected-views.begin());
        const double yaw=index<task.goal.observation_yaws.size()?task.goal.observation_yaws[index]:*base_yaw_;
        if(task.floor_attempt)pct.observation_task(version,"floor_attempt",task.goal.id,action.position,yaw);
        observation_task_=std::move(observation);
      }
      if(action.targeted) {
        report("pct_blocker_observer_reached","target_view_refreshed");return;
      }
      recovery_.blocker_recovery_.reset();
      report("pct_blocker_delegation_reached");return;
    }
    const double start_ground=task.motion_height_band?(*task.motion_height_band)[0]:
        task.motion_start[2]-options_.layer_body_height_;
    const bool stop_verified=std::abs(ground[2]-start_ground)<=step_limit+1e-7 &&
        verified_short_recovery_stop(task.motion_start,{action.position[0],action.position[1]},
            stop,*base_yaw_-task.motion_yaw).has_value();
    if(task.platform_shift) {
      if(!stop_verified) {finish_blocker_recovery("pct_landing_shift_stop_unverified");return;}
      policy_.cross_task_.finish_reposition(cross_ground_pose());
      recovery_.blocker_recovery_.reset();
      if(refresh_exploration_height())report("pct_height_band_changed","prefer_same_height_frontiers");
      return;
    }
    if(stop_verified && task.unsafe_start &&
       pct.start_ready(version,*base_,task.motion_height_band)) {
      if(!navigation_goal_ && !task.goal.observations.empty())
        navigation_goal_=NavigationGoal{task.goal,task.selection_policy,task.platform,task.blockers,current};
      if(task.cross_layer)policy_.cross_task_.finish_reposition(cross_ground_pose());
      recovery_.blocker_recovery_.reset();
      if(navigation_goal_) {navigation_goal_->full_first=true;navigation_goal_->retry_at=current;}
      report("pct_blocker_start_recovered","verified_scan_local_escape");return;
    }
    if(stop_verified) {
      const auto yaw=task.planner.scan_heading(pct,version,*base_,base_attitude_,action.gap,
          task.blockers,options_.layer_body_height_,constraints,task.cross_layer &&
          std::none_of(task.blockers.begin(),task.blockers.end(),
              [&](const auto &blocker){return blocker.point==action.gap;}));
      if(yaw) {
        if(task.cross_layer)policy_.cross_task_.finish_reposition(cross_ground_pose());
        start_scan({Kind::scan,*base_,action.gap,*yaw},true);return;
      }
    }
    if(task.navigation && note_navigation_recovery(false)) {
      finish_blocker_recovery("navigation_recovery_no_progress");return;
    }
    task.replan=true;
  }
  if(task.action)return;
  const auto &goal=task.goal;
  std::optional<Point> target;
  if(!goal.observations.empty()) {
    target=goal.observations.front();
    (*target)[2]+=options_.layer_body_height_;
  }
  // Initial acquisition is a recovery phase even before four-foot contact
  // is authorized. Do not mistake its temporary lack of contact permission
  // for a runtime inflated-start escape and bypass the standing-up workflow.
  const bool acquiring_start=!recovery_.startup_finished_ && policy_.floor_number_==0 &&
      !task.cross_layer && !task.navigation;
  if(acquiring_start && task.startup_delegate_failures>=options_.startup_delegate_attempts_) {
    report("pct_startup_delegate_waiting","navigation_attempt_budget");return;
  }
  if(task.unsafe_start && !acquiring_start) {
    task.scan_managed=true;
    report("scan_escape_pending","SCAN_owns_candidates_and_motion");return;
  }
  if(task.replan) {
    task.replan=false;
    if(task.navigation) {
      if(base_)recovery_.save_attempts(*base_,std::move(task.planner));
      recovery_.blocker_recovery_.reset();
      if(navigation_goal_)navigation_goal_->retry_at=current;
      report("navigation_replan_after_observation");return;
    }
    if(task.cross_layer && options_.floor_exploration_ && !task.floor_attempt) {
      recovery_.save_attempts(*base_, std::move(task.planner));
      recovery_.blocker_recovery_.reset();
      return;
    }
    if(target) {
      pct_round_deadline_=wall_now()+options_.pct_round_budget_;
      pct_observation_progress_.erase(goal.id);
      std::vector<PctUnknownBlocker> refreshed;
      std::string failure;
      if(prepare_route({goal.frontier[0],goal.frontier[1]},no_grid,external_obstacles_,
                      task.cross_layer && !task.floor_attempt?"pct_stair_replan_after_gap_scan":task.selection_policy,
                      0.,&goal,std::nullopt,RecoveryRequest::position,false,task.platform,
                      &failure,&refreshed)) {
        recovery_.blocker_recovery_.reset();return;
      }
      if(refreshed.empty() &&
         (failure=="pct_planning_timeout" || failure=="planning_budget_exhausted")) {
        if(!goal.observations.empty()) {
          if(!navigation_goal_)navigation_goal_=NavigationGoal{goal,task.selection_policy,task.platform,{},0.};
          navigation_goal_->blockers.clear();navigation_goal_->full_first=true;
          navigation_goal_->retry_at=wall_now()+.25;
          recovery_.blocker_recovery_.reset();
          report("navigation_compute_retry","complete_route_budget");return;
        }
        task.floor_failure="floor_route_timeout";
        finish_blocker_recovery("pct_blocker_replan_timeout");return;
      }
      task.blockers=std::move(refreshed);
    } else if(!task.unsafe_start) {
      // With no original endpoint the controller must find a new measured
      // continuation from the refreshed map.
      if(task.floor_attempt)pct.observation_task(version,"cancel",0,*base_);
      recovery_.save_attempts(*base_, std::move(task.planner));
      recovery_.blocker_recovery_.reset();return;
    }
  }
  const bool can_move=planner_occupancy_fresh(current) && raw_occupancy_wall_>0. &&
      current-raw_occupancy_wall_<=options_.occupancy_timeout_ &&
      (output_.recovery_reverse_subscribers()>0 ||
       (output_.recovery_goal_ready && output_.recovery_goal_ready()));
  const auto stance_clear=[&](const Point &p) {
    return !scan_start_inflated(p,constraints.ascent.value_or(*base_yaw_));
  };
  // Review only evidence recorded by the failed route/arrival check. Do not
  // append unrelated stair/rail gaps just because ascent is active.
  const std::vector<Point> review;
  const auto action = recovery_.next_action(snapshot, version, base_attitude_, constraints,
      can_move, stance_clear, review, options_.recovery_goal_xy_tolerance_);
  if(!action) {
    if(!task.planner.observer_diagnostics().empty())
      RCLCPP_INFO(logger_,"Recovery observer diagnostics: %s",task.planner.observer_diagnostics().c_str());
    for(const auto &[reason,count]:task.planner.rejections())
      RCLCPP_INFO(logger_,"Recovery candidate rejected: %s count=%zu",reason.c_str(),count);
    if(task.planner.pending()) {
      report("pct_blocker_observer_search_pending","checking_next_safe_observer");return;
    }
    if(!task.cross_layer && pct.start_ready(version,*base_)) {
      if(task.unsafe_start && task.goal.observations.empty()) {
        recovery_.blocker_recovery_.reset();
        report("pct_blocker_start_recovered");return;
      }
    } else if(!task.cross_layer && !task.unsafe_start) {
      task.unsafe_start=true;return;
    } else if(!task.cross_layer && (task.unsafe_start || task.delegation_started)) {
      task.retry_wait=BlockerRecovery::RetryWait{*base_,pct.recovery_evidence(version,*base_),
                                                 nearby_evidence(*base_),ground[2],feet_stable};
      report("pct_blocker_recovery_waiting","no_other_safe_delegate_goal");return;
    }
    if(!task.cross_layer && task.goal.observations.empty()) {
      task.retry_wait=BlockerRecovery::RetryWait{*base_,blocker_recovery_evidence(task),
          nearby_evidence(*base_),ground[2],feet_stable};
      report("pct_blocker_recovery_waiting","no_verified_view_for_support_footprint");return;
    }
    finish_blocker_recovery("pct_blocker_no_verified_action");return;
  }
  if(action->kind==Kind::scan) {start_scan(*action);return;}
  if(output_.recovery_goal_ready && output_.recovery_goal_ready()) {
    // Evidence recovery chose a checked observer/approach. The local backend
    // still owns its route and any escape manoeuvres; retain this task so
    // arrival is followed by the requested observation, not a fresh recovery.
    task.motion_start=*base_;task.motion_yaw=*base_yaw_;
    task.motion_height_band=constraints.height_band;
    auto destination=*action;
    if(!task.unsafe_start && !task.blockers.empty())destination.targeted=true;
    if(dispatch_local_recovery(destination))return;
    finish_blocker_recovery("local_recovery_no_safe_destination");return;
  }
  task.action=action;
  task.motion_start=*base_;
  task.motion_yaw=*base_yaw_;
  task.motion_height_band=constraints.height_band;
  const bool delegate=action->kind==Kind::delegate;
  if(delegate && !action->targeted)task.delegation_started=true;
  if(action->targeted)
    RCLCPP_INFO(logger_,"Targeted blocker observer: gap=(%.3f,%.3f,%.3f) stance=(%.3f,%.3f,%.3f) yaw=%.3f",
        action->gap[0],action->gap[1],action->gap[2],action->position[0],action->position[1],
        action->position[2],action->yaw);
  const auto request=delegate?RecoveryRequest::delegate:
      action->kind==Kind::reverse?RecoveryRequest::reverse:RecoveryRequest::shift;
  if(prepare_route({action->position[0],action->position[1]},no_grid,external_obstacles_,
                   delegate?"pct_blocker_scan_delegate":"pct_blocker_reposition",0.,nullptr,
                   action->position,request,true,delegate?task.motion_height_band:std::nullopt))return;
  task.action.reset();
  if(delegate)report("pct_blocker_delegate_rejected",recovery_.recovery_last_failure_);
}

bool ExplorationController::delegate_local_recovery(double current) {
  if(!recovery_.blocker_recovery_)return false;
  auto &task=*recovery_.blocker_recovery_;
  if(task.local_goal_delegated) {
    if(task.stopped_pose) {
      if(task.action && task.action->targeted) {
        // Reaching an observer is not proof that its missing map cells were
        // measured. Rejoin the existing fresh-map, stop-check and scan phase
        // with the same blockers and failed-view history.
        task.local_goal_delegated=false;
        report("local_recovery_observer_reached","verify_stop_then_observe");
        return false;
      }
      // Final backend receipt is for the original safe destination, never an
      // intermediate side step. Ordinary observation remains a separate task.
      recovery_.save_attempts(*task.stopped_pose,std::move(task.planner));
      if(task.navigation)navigation_goal_.reset();
      recovery_.startup_finished_=true;recovery_.blocker_recovery_.reset();
      report("local_recovery_completed","backend_final_destination_reached");
    } else report("local_recovery_executing","backend_owns_spline_escape_and_retries");
    return true;
  }
  if(task.action || !output_.recovery_goal ||
     !output_.recovery_goal_ready || !output_.recovery_goal_ready())return false;
  if(paused_ || options_.observation_only_ || !ready_ || !base_ || !base_yaw_ ||
     current-base_wall_>options_.odom_timeout_)return true;
  if(!layer_map_fresh()) {report("local_recovery_waiting","safe_destination_map_stale");return true;}
  LayerMapReadPhase read(*shared_layer_,true);
  if(!read.ready()) {
    // A recovery must catch the same short reader turn as ordinary planning;
    // polling only at 1 Hz can repeatedly miss the writer's 250 ms window.
    map_read_retry_=true;
    report("local_recovery_waiting",std::string("safe_destination_")+read.failure());return true;
  }
  map_read_retry_=false;
  auto targets=task.goal.observations;
  if(targets.empty() && navigation_goal_)targets=navigation_goal_->target.observations;
  if(targets.empty()) {
    // No navigation endpoint and a safe origin means this is an evidence
    // task. Arbitrary nearby safe points neither observe its gap nor settle
    // it; let the observer planner select the destination below instead.
    if(!task.unsafe_start)return false;
    targets=shared_layer_->pct->recovery_targets(shared_layer_->current_version.load(),*base_);
  }
  std::optional<Point> selected;
  for(auto target:targets) {
    target[2]+=options_.layer_body_height_;
    if(std::hypot(target[0]-(*base_)[0],target[1]-(*base_)[1])<=options_.observation_goal_xy_tolerance_)continue;
    const auto safe=shared_layer_->pct->observation_task(shared_layer_->current_version.load(),
        "navigation_arrival",0,target,0.,options_.observation_goal_xy_tolerance_);
    if(safe.ready){selected=target;break;}
  }
  if(!selected)return false; // No safe destination: retain observation-only evidence acquisition.
  return dispatch_local_recovery({PctRecoveryAction::Kind::delegate,*selected,{},*base_yaw_});
}

bool ExplorationController::dispatch_local_recovery(const PctRecoveryAction &action) {
  if(!recovery_.blocker_recovery_ || !base_ || !base_yaw_)return false;
  auto &task=*recovery_.blocker_recovery_;
  const auto target=action.position;
  PlannerResult plan;plan.kind=PlannerKind::recovery_layer;plan.source="recovery_local_goal";
  plan.reason="ok";plan.backend_metadata="{\"route_validated\":false,\"owner\":\"local_backend\",\"goal_only\":true}";
  auto &goal=plan.goal;goal.goal_id=++goal_id_;goal.attempt_id=++planning_attempt_id_;
  goal.occupancy_version=map_.version();goal.layer_version=shared_layer_->current_version.load();
  goal.mode=ExplorationMode::recovery;goal.recovery_request=RecoveryRequest::delegate;
  goal.target=goal.observation={target[0],target[1]};goal.observation_xyz=target;
  goal.xy_tolerance=options_.observation_goal_xy_tolerance_;
  plan.route.points={goal.observation};plan.waypoints={goal.observation};plan.xyz={target};
  if(!path_processor_.load(goal,plan,true))return false;
  task.local_goal_delegated=true;
  // The backend receives a destination only, even if evidence search chose
  // a short reposition; it decides its own spline/escape implementation.
  task.action=action;task.action->kind=PctRecoveryAction::Kind::delegate;
  task.stopped_pose.reset();task.replan=false;
  control_mode_=ExplorationMode::recovery;
  publish_target(goal.target,"backend_owned_recovery_goal");
  if(!active_) {task.local_goal_delegated=false;task.action.reset();reset_planned_route();return false;}
  report("local_recovery_executing","safe_destination_delegated");return true;
}

void ExplorationController::run_scan_escape(double current) {
  auto &task=*recovery_.blocker_recovery_;
  if(delegate_local_recovery(current))return;
  if(!task.action && output_.recovery_goal_ready && output_.recovery_goal_ready()) {
    finish_blocker_recovery("local_recovery_no_safe_destination");return;
  }
  if(paused_ || options_.observation_only_ || !ready_ || !base_ || !base_yaw_ ||
     current-base_wall_>options_.odom_timeout_ || current-yaw_wall_>options_.odom_timeout_) {
    report("scan_escape_waiting","fresh_pose_or_control_required");return;
  }
  // Passive measured returns can repair a PCT-only start failure without
  // requiring a movement. This is a nonblocking positive shortcut, never a
  // PCT veto on SCAN candidates, and cannot override a SCAN-blocked stance.
  if(!task.scan_stance_blocked && !task.action && !task.escape_completed && layer_map_fresh()) {
    LayerMapReadPhase read(*shared_layer_,true);
    if(read.ready() && shared_layer_->pct->start_ready(shared_layer_->current_version.load(),*base_)) {
      if(!navigation_goal_ && !task.goal.observations.empty())
        navigation_goal_=NavigationGoal{task.goal,task.selection_policy,task.platform,task.blockers,current};
      recovery_.startup_finished_=true;recovery_.blocker_recovery_.reset();
      if(navigation_goal_) {navigation_goal_->full_first=true;navigation_goal_->retry_at=current;}
      policy_.cross_priority_pending_=true;
      report("pct_blocker_start_recovered","fresh_measured_support");return;
    }
  }
  // A SCAN receipt retires the local action. Global support is checked ONLY
  // afterwards, and a busy PCT commit never holds the local transaction lock.
  if(task.action) {
    if(!task.stopped_pose) {report("scan_escape_executing");return;}
    task.action.reset();task.stopped_pose.reset();task.escape_completed=true;
  }
  std::string revalidation_wait;
  // Consume a pending SCAN reply before any optional global-map check. A
  // writer must not expire an already certified local-exit proposal.
  if(task.escape_completed && !task.escape_pending) {
    if(!layer_map_fresh())revalidation_wait="global_map_stale";
    else {
      LayerMapReadPhase read(*shared_layer_,true);
      if(!read.ready())revalidation_wait="global_map_read_busy";
      else if(shared_layer_->pct->start_ready(shared_layer_->current_version.load(),*base_)) {
      if(!navigation_goal_ && !task.goal.observations.empty())
        navigation_goal_=NavigationGoal{task.goal,task.selection_policy,task.platform,task.blockers,current};
      recovery_.startup_finished_=true;recovery_.blocker_recovery_.reset();
      if(navigation_goal_) {navigation_goal_->full_first=true;navigation_goal_->retry_at=current;}
      policy_.cross_priority_pending_=true;
      report("pct_blocker_start_recovered","verified_scan_local_escape");return;
      }
    }
    // Keep the successful-stop proof while waiting for delayed global
    // evidence, even after the local attempt budget is exhausted. Clear it
    // only when another physical action is actually dispatched.
    if(!revalidation_wait.empty()) {
      report("scan_escape_completed",revalidation_wait);return;
    }
  }
  // Reopening a failed recovery depends on LOCAL obstacle/pose evidence,
  // never on PCT start admission or PCT candidate enumeration.
  std::uint64_t signature=0xcbf29ce484222325ULL;
  const auto include=[&](const std::vector<XY>&points,std::uint64_t salt) {
    std::uint64_t sum=0,count=0;
    for(const auto&p:points)if(std::hypot(p[0]-(*base_)[0],p[1]-(*base_)[1])<=1.2) {
      const auto x=std::uint64_t(std::llround(p[0]*1000)),y=std::uint64_t(std::llround(p[1]*1000));
      sum+=(x*0x9e3779b97f4a7c15ULL)^(y*0xbf58476d1ce4e5b9ULL);++count;
    }
    signature^=sum+count*salt;
  };
  include(raw_obstacles_,0x94d049bb133111ebULL);include(external_obstacles_,0x9e3779b97f4a7c15ULL);
  const bool feedback_fresh=scan_execution_ && current-scan_execution_wall_<=options_.odom_timeout_ &&
      scan_execution_->header.frame_id==options_.frame_id_;
  signature^=planner_occupancy_fresh(current)?0x10001ULL:0;
  signature^=raw_occupancy_wall_>0. && current-raw_occupancy_wall_<=options_.occupancy_timeout_?0x20002ULL:0;
  signature^=output_.scan_escape_ready && output_.scan_escape_ready()?0x40004ULL:0;
  if(scan_execution_ && !feedback_fresh) {
    report("scan_escape_waiting","fresh_SCAN_execution_state_required");return;
  }
  if(feedback_fresh && !scan_execution_->stopped) {
    report("scan_escape_waiting","scan_motion_stopping");return;
  }
  if(task.retry_wait) {
    const bool moved=std::hypot((*base_)[0]-task.retry_wait->pose[0],(*base_)[1]-task.retry_wait->pose[1])>=.10 ||
        std::abs((*base_)[2]-task.retry_wait->pose[2])>=.05;
    const bool service_returned=task.escape_reason=="scan_escape_service_unavailable" && output_.scan_escape_ready && output_.scan_escape_ready();
    if(!moved && !service_returned && task.escape_signature==signature) {
      if(!revalidation_wait.empty())report("scan_escape_completed",revalidation_wait);
      else report("scan_escape_waiting",task.escape_reason);
      return;
    }
    task.retry_wait.reset();task.escape_attempts=0;task.escape_tried.clear();
  }
  const auto wait=[&](const std::string &reason) {
    task.escape_pending=0;task.escape_reason=reason;task.escape_signature=signature;
    task.retry_wait=BlockerRecovery::RetryWait{*base_,std::nullopt,std::nullopt,0.,false};
    report("scan_escape_waiting",reason);
  };
  if(current<task.escape_retry_at)return;
  if(!output_.scan_escape || !output_.recovery_escape) {wait("scan_escape_transport_unavailable");return;}
  if(task.escape_pending) {
    if(!task.escape_reply && current-task.escape_requested<=options_.scan_escape_timeout_) {
      report("scan_escape_selecting","SCAN_local_obstacle_check");return;
    }
    task.escape_pending=0;
    if(!task.escape_reply || !task.escape_target) {
      const auto reason=task.escape_reply?task.escape_reason:"scan_escape_service_timeout";
      if(reason!="scan_escape_no_safe_exit" && task.escape_attempts<options_.scan_escape_attempts_) {
        task.escape_retry_at=current+options_.scan_escape_timeout_*.25;report("scan_escape_selecting",reason);return;
      }
      wait(reason);return;
    }
    const auto target=*task.escape_target;task.escape_tried.push_back(target);
    if(current-task.escape_requested>options_.scan_escape_timeout_ ||
       std::hypot((*base_)[0]-task.escape_origin[0],(*base_)[1]-task.escape_origin[1])>.025 ||
       std::abs((*base_)[2]-task.escape_origin[2])>.025 ||
       std::abs(std::remainder(*base_yaw_-task.escape_yaw,2.*M_PI))>.05) {
      report("scan_escape_selecting","proposal_moved_or_expired");return;
    }
    if(!std::isfinite(target[0])||!std::isfinite(target[1])||!std::isfinite(target[2])) {wait("scan_escape_invalid_target");return;}
    // This stages a SCAN-certified action, not a PCT route. Do not call
    // stage_route/cross_ground_pose or any terrain/parking query here.
    task.action=PctRecoveryAction{PctRecoveryAction::Kind::shift,target,{},*base_yaw_};
    task.motion_start=*base_;task.motion_yaw=*base_yaw_;task.motion_height_band.reset();task.replan=false;task.escape_completed=false;
    PlannerResult plan;plan.kind=PlannerKind::recovery_layer;plan.source="recovery_scan_escape";plan.reason="ok";
    plan.backend_metadata="{\"owner\":\"SCAN\",\"automatic_candidates\":true}";
    auto &goal=plan.goal;goal.goal_id=++goal_id_;goal.attempt_id=++planning_attempt_id_;
    goal.occupancy_version=map_.version();goal.layer_version=0;goal.mode=ExplorationMode::recovery;
    goal.recovery_request=RecoveryRequest::shift;goal.recovery_yaw=*base_yaw_;
    goal.target=goal.observation={target[0],target[1]};goal.observation_xyz=target;
    plan.route.points={{(*base_)[0],(*base_)[1]},{target[0],target[1]}};plan.waypoints={goal.observation};
    if(path_processor_.load(goal,plan,true)) {
      control_mode_=ExplorationMode::recovery;publish_planned_path(plan.route);
      publish_target(goal.target,"scan_local_escape");
      if(active_) {report("scan_escape_dispatched","SCAN_selected_local_exit");return;}
    }
    task.action.reset();reset_planned_route();wait("scan_escape_dispatch_rejected");return;
  }
  if(task.escape_attempts>=options_.scan_escape_attempts_) {
    if(!revalidation_wait.empty())report("scan_escape_completed",revalidation_wait);
    else wait("scan_escape_attempt_budget");
    return;
  }
  const auto id=++scan_escape_generation_;
  task.escape_pending=id;task.escape_requested=current;task.escape_reply=false;task.escape_target.reset();
  task.escape_origin=*base_;task.escape_yaw=*base_yaw_;++task.escape_attempts;
  // Empty candidates asks SCAN to generate candidates, including startup
  // blind areas. It never authorizes motion or pretends a PCT-safe corridor.
  output_.scan_escape(*base_,*base_yaw_,0,{},[this,id](auto target,std::string reason) {
    if(!recovery_.blocker_recovery_ || recovery_.blocker_recovery_->escape_pending!=id)return;
    auto &task=*recovery_.blocker_recovery_;
    task.escape_reply=true;task.escape_target=target;task.escape_reason=std::move(reason);
  });
  report("scan_escape_selecting","SCAN_automatic_candidates_requested");
}

void ExplorationController::recover_blocked_ascent(const PctFrontier &forward) {
  if(resume_pending_blocker_recovery())return;
  if(!policy_.pct_frontiers_.unknown_blockers.empty() &&
     begin_blocker_recovery(forward,policy_.pct_frontiers_.unknown_blockers,true))return;
  if(pct_stair_search_pending_ || policy_.pct_frontiers_.query_pending) {
    report("cross_layer_waiting_for_forward_route","candidate_search_pending");return;
  }
  if(begin_blocker_recovery(forward,policy_.pct_frontiers_.unknown_blockers,true))return;
  defer_cross_layer("no_forward_route");
  report("cross_layer_deferred",policy_.cross_task_.reason());
}

}  // namespace legbot_exploration
