#include "legbot_exploration/route_orchestrator.hpp"
#include "legbot_exploration/recovery_planner.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <mutex>
#include <shared_mutex>

namespace legbot_exploration {
const char *recovery_request_name(RecoveryRequest request) {
  switch(request) {
    case RecoveryRequest::position:return "position";
    case RecoveryRequest::reverse:return "reverse";
    case RecoveryRequest::shift:return "shift";
    case RecoveryRequest::turn:return "turn";
    case RecoveryRequest::delegate:return "delegate";
  }
  return "invalid";
}
namespace {
// The map owner drops observations while a planning reader holds this guard.
using LayerRead=LayerMapReadPhase;
bool layer_available(const PlanningGoal &g,const PlanningSnapshot &s) {
  return s.layer_fresh && s.shared_layer && s.shared_layer->pct &&
      g.layer_version==s.shared_layer->current_version.load();
}

bool short_action_clear_of_scan_obstacles(const PlanningSnapshot &s,const XY &target,double stop_lead) {
  const double radius=s.settings.robot_radius+s.settings.waypoint_safety_margin;
  const double half_cell=s.settings.planner_occupancy_resolution*.5;
  const double dx=target[0]-s.base[0],dy=target[1]-s.base[1];
  const double length=std::hypot(dx,dy);
  const int samples=static_cast<int>(std::ceil(length/.04));
  for(const auto &obstacle:*s.scan_raw_obstacles) {
    const auto clearance=[&](double t) {
      return std::hypot(std::max(0.,std::abs(s.base[0]+t*dx-obstacle[0])-half_cell),
                        std::max(0.,std::abs(s.base[1]+t*dy-obstacle[1])-half_cell));
    };
    const double initial=clearance(0.);
    if(initial>radius+length) continue;
    double previous=initial;
    for(int i=1;i<=samples;++i) {
      const double d=clearance(static_cast<double>(i)/samples);
      if(d+1e-6<std::min(radius,previous)) return false;
      previous=d;
    }
    if(clearance(1.-stop_lead/length)+1e-6<radius) return false;
  }
  return true;
}

std::array<long,5> blocker_stance_key(const Point &gap,const Point &stance) {
  return {std::lround(gap[0]*100.),std::lround(gap[1]*100.),std::lround(gap[2]*20.),
          std::lround(stance[0]*10.),std::lround(stance[1]*10.)};
}

std::array<long,6> blocker_scan_key(const PctObservationPose &view) {
  const auto key=blocker_stance_key(view.gap,view.stance);
  return {key[0],key[1],key[2],key[3],key[4],std::lround(std::remainder(view.yaw,2*M_PI)*10.)};
}

bool still_unknown(PctBackend &map,std::uint64_t version,const Point &p,double body_height) {
  return map.observation_task(version,"blocker_pending",0,
      {p[0],p[1],p[2]+body_height}).ready;
}

bool verified_pct_short_move(const PlanningSnapshot &s,std::uint64_t version,const Point &target,bool reverse) {
  if(!s.scan_raw_obstacles ||
     !short_action_clear_of_scan_obstacles(s,{target[0],target[1]},reverse?.04:.07))return false;
  auto &map=*s.shared_layer->pct;
  return (reverse?map.plan_stair_reverse(version,s.base,target):map.plan_shift(version,s.base,target)).reason=="ok";
}
}

std::optional<double> verified_short_recovery_stop(
    const Point &start,const XY &target,const Point &stop,double yaw_error,bool partial_reverse) {
  const double vx=target[0]-start[0],vy=target[1]-start[1];
  const double length=std::hypot(vx,vy);
  if(length<1e-6)return std::nullopt;
  const double dx=stop[0]-start[0],dy=stop[1]-start[1];
  const double along=(dx*vx+dy*vy)/length,across=(dy*vx-dx*vy)/length;
  if(along>length+.05 || along<-.03 || std::abs(across)>.06 ||
     std::abs(std::remainder(yaw_error,2*M_PI))>.30 ||
     (!partial_reverse && std::hypot(along-length,across)>.08))return std::nullopt;
  return along;
}

std::vector<XY> stair_recovery_repositions(
    PctBackend &map,std::uint64_t version,const Point &base,const Point &forward,double yaw,double ascent,
    double tread_height,double max_step,bool reverse,
    const std::function<bool(const Point &,double)> &scan_inflated) {
  const double c=std::cos(yaw),s=std::sin(yaw);
  const auto inflated=[&](const Point &p) {
    return scan_inflated(p,std::atan2(forward[1]-p[1],forward[0]-p[0]));
  };
  const XY height_band{tread_height,std::min(.16,max_step)};
  std::vector<XY> out;
  if(reverse) {
    for(double length:{.25,.30,.35,.40}) {
      const XY target{base[0]-length*c,base[1]-length*s};
      Point stop{target[0],target[1],base[2]};
      const auto landing=map.point_check(version,stop,false,std::nullopt,0.,false,height_band);
      if(!landing.ready || !landing.ground_z)continue;
      stop[2]=base[2]+*landing.ground_z-tread_height;
      if(!inflated({target[0]+.06*c,target[1]+.06*s,stop[2]}) &&
         !map.observation_poses(version,base,Point{0.,0.,yaw},
             {Point{target[0],target[1],*landing.ground_z}},std::nullopt,std::nullopt,
             height_band,stop,.15,0).empty())out.push_back(target);
    }
  } else {
    for(double offset:{.22,-.22}) {
      Point target{base[0]-offset*std::sin(ascent),base[1]+offset*std::cos(ascent),base[2]};
      const auto landing=map.point_check(version,target,false,std::nullopt,0.,false,height_band);
      if(!landing.ready || !landing.ground_z)continue;
      target[2]+=*landing.ground_z-tread_height;
      if(inflated(target))continue;
      const auto support=[&](double distance) {
        const Point p{target[0]+distance*c,target[1]+distance*s,target[2]};
        return map.point_check(version,p,false,std::nullopt,0.,false,height_band).ready;
      };
      if(support(-.20) && support(.20) &&
         !map.observation_poses(version,base,Point{0.,0.,yaw},
             {Point{target[0],target[1],*landing.ground_z}},std::nullopt,std::nullopt,
             height_band,target,.15,0).empty())out.push_back({target[0],target[1]});
    }
  }
  return out;
}

std::optional<PctRecoveryAction> plan_pct_landing_shift(
    const PlanningSnapshot &s,std::uint64_t version,const XY &departure_floor,double tread_height,double ascent) {
  if(!s.layer_fresh || !s.shared_layer || !s.shared_layer->pct || !s.scan_raw_obstacles)return std::nullopt;
  LayerRead read(*s.shared_layer);
  auto &map=*s.shared_layer->pct;
  auto base=s.base;
  base[2]=tread_height+s.body_height;
  const auto platform=map.point_check(version,base,false,departure_floor,ascent,true);
  if(!platform.ready)return std::nullopt;
  const double step_limit=std::min(.16,s.shared_layer->max_step_height);
  for(double distance:{.35,.50,.60,.22}) {
    for(int i=0;i<8;++i) {
      const double angle=ascent+i*M_PI/4.;
      const Point stop{base[0]+distance*std::cos(angle),base[1]+distance*std::sin(angle),base[2]};
      const auto landing=map.point_check(version,stop,false,departure_floor,ascent);
      if(landing.ready && landing.ground_z && std::abs(*landing.ground_z-tread_height)<=step_limit+1e-7 &&
         !map.observation_poses(version,s.base,Point{0.,0.,angle},
             {Point{stop[0],stop[1],tread_height}},std::nullopt,std::nullopt,
             XY{tread_height,step_limit},stop,.15,0).empty() &&
         verified_pct_short_move(s,version,{stop[0],stop[1],s.base[2]},false))
        return PctRecoveryAction{PctRecoveryAction::Kind::shift,stop};
    }
  }
  return std::nullopt;
}

std::optional<double> PctBlockerRecovery::scan_heading(
    PctBackend &map,std::uint64_t version,const Point &position,const Point &attitude,
    const Point &gap,const std::vector<PctUnknownBlocker> &blockers,double body_height,
    const PctRecoveryConstraints &constraints,bool review) {
  if(constraints.permits_scan && !constraints.permits_scan(gap))return std::nullopt;
  if(!map.observation_task(version,"blocker_available",0,
      {gap[0],gap[1],gap[2]+body_height}).ready)return std::nullopt;
  if(!review && !still_unknown(map,version,gap,body_height))return std::nullopt;
  std::vector<Point> gaps{gap};
  for(const auto &blocker:blockers) {
    if(gaps.size()>=12)break;
    if(std::find(gaps.begin(),gaps.end(),blocker.point)==gaps.end())gaps.push_back(blocker.point);
  }
  const auto views=map.observation_poses(
      version,position,attitude,gaps,false,std::nullopt,constraints.height_band,std::nullopt,.15,1,true);
  const auto selected=std::find_if(views.begin(),views.end(),[&](const auto &view){return view.gap==gap;});
  if(selected==views.end() || scans_.count(blocker_scan_key(*selected)))return std::nullopt;
  for(const auto &view:views)
    if(std::abs(std::remainder(selected->yaw-view.yaw,2*M_PI))<=.06)
      scans_.insert(blocker_scan_key(view));
  return selected->yaw;
}

std::optional<PctRecoveryAction> PctBlockerRecovery::next(
    const PlanningSnapshot &s,std::uint64_t version,const Point &attitude,
    const std::vector<PctUnknownBlocker> &blockers,const PctRecoveryConstraints &constraints,
    bool can_move,
    const std::function<bool(const Point &)> &stance_clear,const std::vector<Point> &review,double arrival_tolerance) {
  rejections_.clear();
  pending_=false;
  if(!s.layer_fresh || !s.shared_layer || !s.shared_layer->pct ||
     version!=s.shared_layer->current_version.load()) {
    ++rejections_["map_unavailable_or_changed"];return std::nullopt;
  }
  LayerRead read(*s.shared_layer);
  auto &map=*s.shared_layer->pct;
  const auto partial_stop=[&](const Point &point) {
    if(std::hypot(point[0]-s.base[0],point[1]-s.base[1])<=std::max(.25,arrival_tolerance))return false;
    if(constraints.permits_goal && !constraints.permits_goal(point))return false;
    return std::none_of(delegated_.begin(),delegated_.end(),[&](const Point &old) {
      return std::hypot(point[0]-old[0],point[1]-old[1])<=.20 && std::abs(point[2]-old[2])<=.05;
    });
  };
  std::vector<Point> gaps;
  for(const auto &blocker:blockers) {
    const auto &p=blocker.point;
    const auto state=map.observation_task(version,"blocker_state",0,{p[0],p[1],p[2]+s.body_height});
    if(!state.ready) {++rejections_[state.reason];continue;}
    if(state.reason=="blocker_review_exhausted") {++rejections_[state.reason];continue;}
    // These gaps came from an actual failed route/arrival footprint. A
    // historical route bearing is not evidence that an off-axis gap is irrelevant.
    if(std::find(gaps.begin(),gaps.end(),p)==gaps.end())gaps.push_back(p);
  }
  std::sort(gaps.begin(),gaps.end(),[&](const auto &a,const auto &b) {
    return std::hypot(a[0]-s.base[0],a[1]-s.base[1])<std::hypot(b[0]-s.base[0],b[1]-s.base[1]);
  });
  if(gaps.size()>12)gaps.resize(12);
  for(const auto &point:review)
    if(std::find(gaps.begin(),gaps.end(),point)==gaps.end() &&
       map.observation_task(version,"blocker_available",0,
           {point[0],point[1],point[2]+s.body_height}).ready)gaps.push_back(point);
  const auto can_scan=[&](const Point &point) {
    return !constraints.permits_scan || constraints.permits_scan(point);
  };
  gaps.erase(std::remove_if(gaps.begin(),gaps.end(),[&](const auto &point) {
    if(can_scan(point))return false;
    ++rejections_["stair_scan_budget_exhausted"];return true;
  }),gaps.end());
  if(!gaps.empty() && scans_.size()>=24)++rejections_["recovery_scan_budget_exhausted"];
  if(!gaps.empty() && scans_.size()<24) {
    const auto standing=map.observation_poses(
        version,s.base,attitude,gaps,false,std::nullopt,constraints.height_band,std::nullopt,.15,1,true);
    if(standing.empty())++rejections_["no_safe_stationary_view"];
    for(const auto &view:standing) {
      if(scans_.count(blocker_scan_key(view))) {++rejections_["stationary_view_already_attempted"];continue;}
      for(const auto &other:standing)
        if(std::abs(std::remainder(view.yaw-other.yaw,2*M_PI))<=.06)
          scans_.insert(blocker_scan_key(other));
      return PctRecoveryAction{PctRecoveryAction::Kind::scan,s.base,view.gap,view.yaw};
    }
    if(can_move && moves_.size()<6) {
      const auto views=map.observation_poses(
          version,s.base,attitude,gaps,true,std::nullopt,constraints.height_band);
      if(views.empty())++rejections_["no_safe_short_move_view"];
      for(const auto &view:views) {
        if(view.motion==PctObservationPose::Motion::stationary || scans_.count(blocker_scan_key(view)))continue;
        if(!stance_clear(view.stance)) {++rejections_["short_move_scan_inflated"];continue;}
        const auto key=blocker_stance_key(view.gap,view.stance);
        if(moves_.count(key))continue;
        const XY stop{view.stance[0],view.stance[1]};
        const bool reverse=view.motion==PctObservationPose::Motion::reverse;
        if(constraints.ascent && !reverse) {
          const double dx=stop[0]-s.base[0],dy=stop[1]-s.base[1];
          const int samples=static_cast<int>(std::ceil(std::hypot(dx,dy)/.04));
          bool supported=true;
          for(int i=0;i<=samples && supported;++i) {
            const double t=static_cast<double>(i)/samples;
            for(const auto &contact:constraints.contacts) {
              const Point foot{contact[0]+t*dx,contact[1]+t*dy,
                               contact[2]+s.body_height+t*(view.stance[2]-s.base[2])};
              if(!map.point_check(version,foot,false,std::nullopt,0.,false,
                                  XY{contact[2],std::min(.16,s.shared_layer->max_step_height)},true).ready) {
                supported=false;
                break;
              }
            }
          }
          if(!supported) {++rejections_["shift_contact_support_unverified"];continue;}
        }
        const Point target=view.stance;
        if(!verified_pct_short_move(s,version,target,reverse)) {
          ++rejections_[reverse?"short_reverse_rejected":"short_shift_rejected"];continue;
        }
        moves_.insert(key);
        return PctRecoveryAction{reverse?PctRecoveryAction::Kind::reverse:PctRecoveryAction::Kind::shift,
                                 target,view.gap,attitude[2]};
      }
    }
  }
  // An unsafe start is a motion problem even after every gap was observed.
  // Do not require an observation target (or its larger blind-area disc) to
  // take a short, fully checked escape away from the current inflation.
  if(can_move && !constraints.ascent && moves_.size()<6 &&
     !map.start_ready(version,s.base,constraints.height_band)) {
    for(double distance:{.35,.50,.60,.25})for(int direction=0;direction<8;++direction) {
      const double angle=attitude[2]+M_PI+direction*M_PI/4.;
      Point target{s.base[0]+distance*std::cos(angle),s.base[1]+distance*std::sin(angle),s.base[2]};
      const auto support=map.point_check(version,target,false,std::nullopt,0.,false,constraints.height_band);
      if(!support.ready || !support.ground_z)continue;
      target[2]=*support.ground_z+s.body_height;
      if((constraints.permits_goal && !constraints.permits_goal(target)) || !stance_clear(target))continue;
      const Point support_point{target[0],target[1],*support.ground_z};
      const auto key=blocker_stance_key(support_point,target);
      if(moves_.count(key) || !verified_pct_short_move(s,version,target,false))continue;
      moves_.insert(key);
      return PctRecoveryAction{PctRecoveryAction::Kind::shift,target,support_point,attitude[2]};
    }
    ++rejections_["no_verified_support_escape"];
  }
  // A near-filtered gap can remain invisible from every short-action stance.
  // Reuse the public pose search around that gap, then verify its native route.
  // This recovery may return one step down; ascent progress filters apply to
  // exploration goals, not to a verified observation reposition.
  if(can_move && !gaps.empty()) {
    std::uint64_t geometry=0;
    for(const auto &gap:gaps) {
      const Point lo{gap[0]-2.,gap[1]-2.,gap[2]+s.body_height};
      const Point hi{gap[0]+2.,gap[1]+2.,gap[2]+s.body_height};
      const auto stamp=map.recovery_evidence(version,lo,hi);
      if(!stamp){++rejections_["observer_evidence_unavailable"];return std::nullopt;}
      geometry^=*stamp+0x9e3779b9+(geometry<<6)+(geometry>>2);
    }
    if(observer_geometry_ && *observer_geometry_!=geometry)observer_routes_.clear();
    observer_geometry_=geometry;
    // Native routes cannot start inside an unobserved footprint. Wait for
    // measured start repair or an independently verified short recovery;
    // different destinations cannot repair the same invalid actual start.
    if(!map.start_ready(version,s.base,constraints.height_band)) {
      ++rejections_["targeted_route_start_unverified"];return std::nullopt;
    }
    const std::vector<Point> targets(gaps.begin(),gaps.begin()+std::min<std::size_t>(3,gaps.size()));
    bool observer_pending=false;
    const auto views=map.observation_poses(version,s.base,attitude,targets,std::nullopt,
        std::nullopt,constraints.height_band,std::nullopt,arrival_tolerance,1,false,true,
        &observer_pending,&observer_diagnostics_);
    if(views.empty())++rejections_["no_safe_navigation_candidate"];
    for(const auto &view:views) {
      if(std::hypot(view.stance[0]-s.base[0],view.stance[1]-s.base[1])<=arrival_tolerance ||
         scans_.count(blocker_scan_key(view)))continue;
      if(!stance_clear(view.stance)) {++rejections_["targeted_observer_scan_inflated"];continue;}
      if(std::any_of(observer_routes_.begin(),observer_routes_.end(),[&](const Point &old) {
        return std::hypot(old[0]-view.stance[0],old[1]-view.stance[1])<=.20 &&
               std::abs(old[2]-view.stance[2])<=.05;
      }))continue;
      PctNavigationOptions options;
      options.floor=constraints.height_band;options.budget=.20;
      options.xy_tolerance=arrival_tolerance;
      options.minimum_stop_ground=constraints.minimum_stop_ground;
      options.stop_validator=stance_clear;
      options.partial_stop_validator=partial_stop;
      const auto route=map.navigate(version,s.base,view.stance,options);
      if(route.reason!="ok" && route.reason!="pct_partial_route") {
        ++rejections_["observer_route:"+route.reason];
        if(route.reason!="pct_planning_timeout")observer_routes_.push_back(view.stance);
        continue;
      }
      if(route.points.empty())continue;
      const auto endpoint=route.points.back();
      if(std::hypot(endpoint[0]-s.base[0],endpoint[1]-s.base[1])<=arrival_tolerance)continue;
      if(route.reason=="ok") {
        std::string diagnostic;
        const auto optical=map.observation_poses(version,s.base,attitude,targets,std::nullopt,
            std::nullopt,constraints.height_band,view.stance,arrival_tolerance,1,false,false,nullptr,&diagnostic);
        observer_routes_.push_back(view.stance);
        if(optical.empty()) {
          ++rejections_["observer_optical_rejected"];
          observer_diagnostics_=diagnostic;
          continue;
        }
        delegated_.push_back(view.stance);
        return PctRecoveryAction{PctRecoveryAction::Kind::delegate,view.stance,
                                 optical.front().gap,optical.front().yaw,true,route};
      }
      const auto parking=map.observation_task(version,"navigation_arrival",0,endpoint,0.,arrival_tolerance);
      if(!parking.ready || !stance_clear(endpoint) ||
         (constraints.permits_goal && !constraints.permits_goal(endpoint)))continue;
      delegated_.push_back(endpoint);
      return PctRecoveryAction{PctRecoveryAction::Kind::delegate,endpoint,view.gap,view.yaw,true,route};
    }
    if(observer_pending) {pending_=true;return std::nullopt;}
    // No directly observable station: use the same full-then-partial native
    // search toward the actual gap for every task, including flat navigation
    // and home recovery. Its route may go sideways/away around a known wall.
    if(delegated_.size()<3) {
      for(const auto &gap:targets) {
        const Point target{gap[0],gap[1],gap[2]+s.body_height};
        PctNavigationOptions options;
        options.floor=constraints.height_band;options.budget=.25;
        options.xy_tolerance=arrival_tolerance;options.minimum_stop_ground=constraints.minimum_stop_ground;
        options.stop_validator=stance_clear;options.partial_stop_validator=partial_stop;
        const auto route=map.navigate(version,s.base,target,options);
        if(route.reason!="ok" && route.reason!="pct_partial_route") {
          ++rejections_["approach_route:"+route.reason];continue;
        }
        if(route.points.empty())continue;
        const auto endpoint=route.points.back();
        if(std::hypot(endpoint[0]-s.base[0],endpoint[1]-s.base[1])<=std::max(.25,arrival_tolerance) ||
           !stance_clear(endpoint) || (constraints.permits_goal && !constraints.permits_goal(endpoint)))continue;
        delegated_.push_back(endpoint);
        return PctRecoveryAction{PctRecoveryAction::Kind::delegate,endpoint,gap,
            std::atan2(gap[1]-endpoint[1],gap[0]-endpoint[0]),true,route};
      }
      // If the closest reachable prefix is the current pose, a corner can
      // require temporarily increasing Euclidean distance. Compare bounded
      // known support alternatives, without demanding immediate visibility.
      std::vector<std::pair<double,Point>> alternatives;
      for(auto point:map.recovery_targets(version,s.base)) {
        point[2]+=s.body_height;
        if((constraints.minimum_stop_ground && point[2]-s.body_height<*constraints.minimum_stop_ground) ||
           !stance_clear(point))continue;
        double remaining=std::numeric_limits<double>::infinity();
        for(const auto &gap:targets)remaining=std::min(remaining,std::hypot(gap[0]-point[0],gap[1]-point[1]));
        alternatives.emplace_back(remaining+.25*std::hypot(point[0]-s.base[0],point[1]-s.base[1]),point);
      }
      std::sort(alternatives.begin(),alternatives.end());
      for(const auto &[score,point]:alternatives) {
        auto action=delegate(s,version,constraints,{point},arrival_tolerance,false);
        if(!action)continue;
        action->targeted=true;
        action->gap=*std::min_element(targets.begin(),targets.end(),[&](const Point &a,const Point &b) {
          return std::hypot(a[0]-point[0],a[1]-point[1])<std::hypot(b[0]-point[0],b[1]-point[1]);
        });
        action->yaw=std::atan2(action->gap[1]-point[1],action->gap[0]-point[0]);
        return action;
      }
    }

  } else if(!can_move)++rejections_["motion_not_ready"];
  if(gaps.empty())++rejections_["no_pending_observation_target"];
  return std::nullopt;
}

std::optional<PctRecoveryAction> PctBlockerRecovery::delegate(
    const PlanningSnapshot &s,std::uint64_t version,const PctRecoveryConstraints &constraints,
    const std::vector<Point> &goals,double arrival_tolerance,bool require_observation) {
  if(!s.layer_fresh || !s.shared_layer || !s.shared_layer->pct)return std::nullopt;
  LayerRead read(*s.shared_layer);
  if(version!=s.shared_layer->current_version.load())return std::nullopt;
  auto &map=*s.shared_layer->pct;
  // Every destination shares this actual origin. Checking it once avoids
  // exhausting all candidate stations against the same invalid start.
  const bool startup=constraints.startup_blind && constraints.contacts.size()==4;
  if(!map.start_ready(version,s.base,constraints.height_band) && !startup) {
    ++rejections_["delegate_route:pct_unsafe_start"];return std::nullopt;
  }
  const double separation=s.settings.robot_radius+s.settings.waypoint_safety_margin;
  const auto bearing=[&](const Point &p) { return std::atan2(p[1]-s.base[1],p[0]-s.base[0]); };
  const auto different_direction=[&](const Point &p) {
    return delegated_.empty() ||
        std::abs(std::remainder(bearing(p)-bearing(delegated_.back()),2*M_PI))>=M_PI/4.;
  };
  if(goals.empty())++rejections_["no_measured_delegate_goal"];
  for(const bool prefer_different_direction:{true,false}) {
    for(const auto &goal:goals) {
      if(different_direction(goal)!=prefer_different_direction ||
         std::hypot(goal[0]-s.base[0],goal[1]-s.base[1])<=arrival_tolerance ||
         (constraints.permits_goal && !constraints.permits_goal(goal)))continue;
      if(std::any_of(delegated_.begin(),delegated_.end(),[&](const Point &previous) {
        return std::hypot(goal[0]-previous[0],goal[1]-previous[1])<=separation &&
               std::abs(goal[2]-previous[2])<=.08;
      }))continue;
      const auto checked=map.point_check(version,goal,false,std::nullopt,0.,false,constraints.height_band);
      if(!checked.ready || !checked.ground_z ||
         std::abs(*checked.ground_z+s.body_height-goal[2])>.02) {
        ++rejections_["delegate_support:"+checked.reason];
        continue;
      }
      // Full arrival acceptance and fallback parking belong to navigate.
      // A rejected final footprint must not suppress a valid safe prefix.
      PctNavigationOptions options;
      options.floor=constraints.height_band;options.minimum_stop_ground=constraints.minimum_stop_ground;
      options.xy_tolerance=arrival_tolerance;options.require_observation=require_observation;
      options.heading=bearing(goal);options.budget=.20;
      options.partial_stop_validator=constraints.permits_goal;
      if(startup) {
        if(!s.scan_raw_obstacles || !short_action_clear_of_scan_obstacles(s,{goal[0],goal[1]},0.)) {
          ++rejections_["startup_scan_corridor_occupied"];continue;
        }
        options.startup_contacts=constraints.contacts;
      }
      const auto route=map.navigate(version,s.base,goal,options);
      if(route.points.empty() || (route.reason!="ok" && route.reason!="pct_partial_route" &&
          route.outcome!=PctResult::Outcome::start_recovery)) {
        ++rejections_["delegate_route:"+route.reason];continue;
      }
      const auto endpoint=route.points.back();
      delegated_.push_back(endpoint);
      return PctRecoveryAction{PctRecoveryAction::Kind::delegate,endpoint,{},0.,false,route};
    }
  }
  return std::nullopt;
}

std::vector<PlannerResult> plan_recovery_request(const PlanningGoal &goal,const PlanningSnapshot &s) {
  if(goal.mode!=ExplorationMode::recovery && goal.recovery_request!=RecoveryRequest::turn) return {};
  const bool finite=std::isfinite(goal.recovery_yaw)&&std::isfinite(goal.recovery_turn_angle)&&
      std::isfinite(goal.observation[0])&&std::isfinite(goal.observation[1]);
  std::vector<PlannerResult> out;
  auto base=[&](bool layer) {
    PlannerResult r;r.goal=goal;r.kind=layer?PlannerKind::recovery_layer:PlannerKind::observation_turn;
    r.source=goal.recovery_request==RecoveryRequest::shift?"recovery_shift":
        goal.recovery_request==RecoveryRequest::reverse?"recovery_reverse":"recovery_turn";
    r.reason="invalid_recovery_request";r.failure_class=PlannerFailureClass::other;return r;
  };
  if(goal.recovery_request==RecoveryRequest::shift) {
    auto r=base(true);
    const double length=std::hypot(goal.observation[0]-s.base[0],goal.observation[1]-s.base[1]);
    if(!finite || !std::isfinite(length) || !goal.request_layer || length<.20-1e-6 || length>.60+1e-6) return {r};
    if(!layer_available(goal,s) || !s.scan_raw_obstacles) {
      r.reason="shift_map_unavailable";r.failure_class=PlannerFailureClass::unavailable;return {r};
    }
    LayerRead read(*s.shared_layer);
    if(!layer_available(goal,s)) {
      r.reason="layer_map_version_changed";r.failure_class=PlannerFailureClass::unavailable;return {r};
    }
    if(!short_action_clear_of_scan_obstacles(s,goal.observation,.07)) {
      r.reason="shift_scan_occupied_corridor";return {r};
    }
    const Point target=goal.observation_xyz.value_or(
        Point{goal.observation[0],goal.observation[1],s.base[2]});
    auto checked=s.shared_layer->pct->plan_shift(goal.layer_version,s.base,target);
    r.reason=checked.reason;r.backend_metadata=std::move(checked.metadata);
    if(r.reason=="ok") {
      for(const auto &p:checked.points)r.route.points.push_back({p[0],p[1]});
      r.waypoints={goal.observation};r.failure_class=PlannerFailureClass::none;
    }
    return {r};
  }
  if(goal.recovery_request==RecoveryRequest::delegate) {
    auto r=base(true);r.kind=PlannerKind::recovery_layer;r.source="recovery_layer";
    if(!finite || !goal.request_layer || !goal.observation_xyz ||
       !std::isfinite((*goal.observation_xyz)[2]) ||
       std::hypot((*goal.observation_xyz)[0]-goal.observation[0],
                  (*goal.observation_xyz)[1]-goal.observation[1])>1e-6) return {r};
    if(!layer_available(goal,s)) {
      r.reason="layer_map_unavailable_or_changed";
      r.failure_class=PlannerFailureClass::unavailable;
      return {r};
    }
    LayerRead read(*s.shared_layer);
    if(goal.layer_version!=s.shared_layer->current_version.load()) {
      r.reason="layer_map_version_changed";
      r.failure_class=PlannerFailureClass::unavailable;
      return {r};
    }
    PctResult route;
    if(goal.navigation_proposal) {
      route=*goal.navigation_proposal;
      if(route.map_version!=goal.layer_version ||
         std::hypot(route.request_start[0]-s.base[0],route.request_start[1]-s.base[1])>1e-4 ||
         std::abs(route.request_start[2]-s.base[2])>1e-4 || route.points.empty() ||
         route.points.back()!=*goal.observation_xyz) {
        r.reason="navigation_proposal_stale";r.failure_class=PlannerFailureClass::unavailable;return {r};
      }
    } else {
      PctNavigationOptions options;
      options.floor=goal.pct_floor;options.minimum_stop_ground=goal.minimum_stop_ground;
      options.xy_tolerance=goal.xy_tolerance.value_or(.15);options.require_observation=goal.require_observation;
      options.heading=goal.observation_yaw;
      route=s.shared_layer->pct->navigate(goal.layer_version,s.base,*goal.observation_xyz,options);
    }
    if(route.outcome==PctResult::Outcome::start_recovery) {
      if(!goal.navigation_proposal || route.points.size()!=1 || !s.scan_raw_obstacles ||
         !short_action_clear_of_scan_obstacles(s,goal.observation,0.)) {
        r.reason="startup_proposal_unavailable_or_occupied";return {r};
      }
      r.kind=PlannerKind::scan_direct;r.source="recovery_scan_direct";
      r.reason=route.reason;r.backend_metadata=route.metadata;r.xyz=route.points;
      r.waypoints={goal.observation};r.failure_class=PlannerFailureClass::none;
      return {r};
    }
    r.kind=PlannerKind::recovery_layer;r.source="recovery_layer";
    r.reason=route.reason;r.route.reason=r.reason;r.backend_metadata=route.metadata;
    r.partial=route.outcome==PctResult::Outcome::partial;
    r.start_ground_z=route.start_ground_z;r.unknown_blockers=route.unknown_blockers;
    if(r.reason=="ok" || r.partial) {
      r.xyz=route.points;
      for(const auto &p:r.xyz) {r.route.points.push_back({p[0],p[1]});r.waypoints.push_back({p[0],p[1]});}
      r.failure_class=PlannerFailureClass::none;
    } else r.failure_class=route.outcome==PctResult::Outcome::invalid_start?
        PlannerFailureClass::unsafe_start:route.outcome==PctResult::Outcome::retry?
        PlannerFailureClass::timeout:PlannerFailureClass::disconnected;
    return {r};
  }
  for(bool layer:{false,true}) {
    if(layer?!goal.request_layer:(!goal.request_occupancy || goal.recovery_request!=RecoveryRequest::turn)) continue;
    auto r=base(layer);
    if(!finite || (goal.recovery_request==RecoveryRequest::turn &&
          (std::abs(goal.recovery_turn_angle)<1e-6 || std::abs(goal.recovery_turn_angle)>2*std::acos(-1.0)))) {out.push_back(r);continue;}
    if(goal.recovery_request==RecoveryRequest::reverse) {
      const XY start{s.base[0],s.base[1]};
      const double length=std::hypot(goal.observation[0]-start[0],goal.observation[1]-start[1]);
      const double along=(goal.observation[0]-start[0])*std::cos(goal.recovery_yaw)+(goal.observation[1]-start[1])*std::sin(goal.recovery_yaw);
      const double lateral=-(goal.observation[0]-start[0])*std::sin(goal.recovery_yaw)+(goal.observation[1]-start[1])*std::cos(goal.recovery_yaw);
      if(length<.20-1e-6 || length>.60+1e-6 || along>=0 || std::abs(lateral)>.01) {out.push_back(r);continue;}
    }
    bool safe=false;
    if(layer) {
      if(!layer_available(goal,s)) {r.reason="layer_map_unavailable_or_changed";r.failure_class=PlannerFailureClass::unavailable;out.push_back(r);continue;}
      LayerRead read(*s.shared_layer);
      if(goal.layer_version!=s.shared_layer->current_version.load()) {r.reason="layer_map_version_changed";out.push_back(r);continue;}
      if(goal.recovery_request==RecoveryRequest::reverse) {
        const Point target=goal.observation_xyz.value_or(
        Point{goal.observation[0],goal.observation[1],s.base[2]});
        if(!s.scan_raw_obstacles || !short_action_clear_of_scan_obstacles(s,goal.observation,.04)) {
          r.reason="stair_reverse_scan_corridor_unverified";out.push_back(r);continue;
        }
        auto native=s.shared_layer->pct->plan_stair_reverse(goal.layer_version,s.base,target);
        r.reason=native.reason;r.backend_metadata=native.metadata;
        for(const auto &p:native.points) r.route.points.push_back({p[0],p[1]});
        safe=r.reason=="ok";
      } else {
        // Circular footprint bounds all intermediate body headings.
        const auto check=s.shared_layer->pct->point_check(goal.layer_version,s.base);
        safe=check.ready;r.reason=check.reason;r.backend_metadata=check.metadata;
      }
    } else {
      if(goal.occupancy_version!=s.occupancy_version) {r.reason="occupancy_map_version_changed";r.failure_class=PlannerFailureClass::unavailable;out.push_back(r);continue;}
      r.route.goal_check=point_safe_check({s.base[0],s.base[1]},OccupancyMapView{s.grid,s.settings,s.scan_obstacles,s.free_observations,s.occupancy_version});
      safe=r.route.goal_check.safe;r.reason=r.route.goal_check.reason();
    }
    if(safe) {
      r.waypoints={goal.observation};r.reason="ok";r.failure_class=PlannerFailureClass::none;
      if(goal.recovery_request==RecoveryRequest::turn) {
        r.kind=PlannerKind::observation_turn;
        r.source="observation_turn";
      }
    }
    out.push_back(std::move(r));
  }
  return out;
}
} // namespace legbot_exploration
