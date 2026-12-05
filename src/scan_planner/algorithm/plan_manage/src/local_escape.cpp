#include <plan_manage/local_escape.h>
#include <sstream>
#include <limits>
#include <cmath>

namespace scan_planner {
LocalEscapeOwner::LocalEscapeOwner(GridMap::Ptr map,std::function<State()> state)
    :map_(std::move(map)),state_(std::move(state)) {
  legbot::NodeHandle nh("~");
  nh.param("recovery/map_timeout",timeout_,1.0);
  nh.param("recovery/proposal_lease",lease_,2.0);
  nh.param("recovery/action_timeout",max_action_time_,10.0);
  nh.param("recovery/candidate_distances",distances_,std::vector<double>{.20,.35,.50,.60});
  nh.param("recovery/candidate_directions",directions_,8);
  nh.param("recovery/prefer_automatic_progress",prefer_automatic_progress_,true);
  if(directions_<4 || directions_>32 || distances_.empty() || distances_.size()>8 ||
     !std::all_of(distances_.begin(),distances_.end(),[](double x){return std::isfinite(x)&&x>=.20&&x<=.60;}))
    throw std::invalid_argument("invalid SCAN local recovery candidate budget");
  if(!std::isfinite(timeout_) || timeout_<=0. || !std::isfinite(lease_) || lease_<=0. ||
     !std::isfinite(max_action_time_) || max_action_time_<=0.)
    throw std::invalid_argument("SCAN recovery timeouts must be finite and positive");
  auto node=legbot::node();
  tolerance_sub_=node->create_subscription<std_msgs::msg::Float64>("/scan/task_xy_tolerance",rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::Float64::ConstSharedPtr m){if(validTaskPositionTolerance(m->data))task_tolerance_=m->data;});
  service_=node->create_service<srv::ChooseLocalEscape>("/scan/choose_local_escape",
      [this](std::shared_ptr<srv::ChooseLocalEscape::Request> req,std::shared_ptr<srv::ChooseLocalEscape::Response> res){choose(*req,*res);});
  request_=node->create_subscription<std_msgs::msg::String>("/scan/recovery_escape_request",10,
      [this](std_msgs::msg::String::ConstSharedPtr msg){bind(*msg);});
  result_=node->create_subscription<std_msgs::msg::String>("/scan/recovery_reverse_result",10,
      [this](std_msgs::msg::String::ConstSharedPtr msg){finish(*msg);});
  failure_=node->create_subscription<std_msgs::msg::String>("/scan/goal_plan_failed",10,
      [this](std_msgs::msg::String::ConstSharedPtr msg){finish(*msg);});
  cancel_=node->create_publisher<std_msgs::msg::String>("/scan/recovery_action_cancel",10);
  admitted_=node->create_publisher<std_msgs::msg::String>("/scan/recovery_reverse_request",10);
  failed_=node->create_publisher<std_msgs::msg::String>("/scan/goal_plan_failed",10);
  timer_=node->create_wall_timer(std::chrono::milliseconds(50),[this]{monitor();});
}
void LocalEscapeOwner::choose(const srv::ChooseLocalEscape::Request &req,srv::ChooseLocalEscape::Response &res) {
  const auto state=state_();
  const double tolerance=req.xy_tolerance==0.?task_tolerance_:req.xy_tolerance;
  if(!validTaskPositionTolerance(tolerance)){res.reason="scan_invalid_task_tolerance";return;}
  res.reason="scan_escape_unavailable";
  if(proposal_ && proposal_->stamp) {res.reason="scan_escape_active";return;}
  if(state.busy || state.other_action) {res.reason="scan_navigation_active";return;}
  if(!state.stopped) {res.reason="scan_motion_stopping";return;}
  if(state.age<0. || state.age>timeout_ || map_->observationAge()<0. || map_->observationAge()>timeout_) {
    res.reason="scan_escape_stale_map_or_pose";return;
  }
  const auto &p=req.origin.pose.position;
  const auto &q=req.origin.pose.orientation;
  const Eigen::Vector3d origin(p.x,p.y,p.z);
  const double yaw=std::atan2(2.*(q.w*q.z+q.x*q.y),1.-2.*(q.y*q.y+q.z*q.z));
  if(!origin.allFinite() || !std::isfinite(yaw) || std::abs(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z-1.)>.01 ||
     req.origin.header.frame_id!=map_->frameId() || (origin-state.position).head<2>().norm()>tolerance ||
     std::abs(std::remainder(yaw-state.yaw,2.*M_PI))>.10 || req.candidates.size()>256) {
    res.reason="scan_escape_invalid_or_moved_origin";return;
  }
  proposal_.reset();
  std::vector<geometry_msgs::msg::Point> candidates=req.candidates;
  if(candidates.empty()) {
    // Empty candidate list delegates GENERATION as well as obstacle admission
    // to SCAN. No global map, PCT start or fabricated terrain is consulted.
    for(double length:distances_)for(int i=0;i<directions_;++i) {
      const double direction=yaw+2.*M_PI*i/directions_;
      geometry_msgs::msg::Point p;p.x=origin.x()+length*std::cos(direction);
      p.y=origin.y()+length*std::sin(direction);p.z=origin.z();candidates.push_back(p);
    }
  }
  double best=-std::numeric_limits<double>::infinity(),best_length=0.;
  for(const auto &p:candidates) {
    const Eigen::Vector3d target(p.x,p.y,p.z);
    const double length=(target-origin).head<2>().norm();
    if(!target.allFinite() || length<.20-1e-6 || length>.60+1e-6 || std::abs(target.z()-origin.z())>.16)continue;
    if(std::any_of(failed_exits_.begin(),failed_exits_.end(),[&](const std::pair<Eigen::Vector3d,Eigen::Vector3d> &failed){
      return (failed.first-origin).head<2>().norm()<.10 && (failed.second-target).head<2>().norm()<.10;}))continue;
    double clearance;GridMap::EscapeCertificate certificate;
    if(!map_->escapeCorridor(origin,target,yaw,&clearance,nullptr,&certificate))continue;
    // First maximize validated clearance. For SCAN-generated recovery, equal
    // clear exits prefer bounded progress: three 0.2m moves can never leave
    // an approximately 0.8m startup blind disk. Explicit candidate callers
    // retain their former shorter-action tie-break.
    const bool longer=req.candidates.empty() && prefer_automatic_progress_;
    if(clearance>best+1e-6 || (std::abs(clearance-best)<=1e-6 &&
       (longer?length>best_length:length<best_length))) {
      best=clearance;best_length=length;proposal_=Proposal{origin,target,yaw,now(),tolerance,0,std::move(certificate)};res.target=p;
    }
  }
  res.success=proposal_.has_value();
  res.reason=res.success?"scan_escape_selected":"scan_escape_no_safe_exit";
  ROS_INFO("[SCAN recovery] candidates=%zu terrain=%llu result=%s",candidates.size(),
      (unsigned long long)req.terrain_version,res.reason.c_str());
}
void LocalEscapeOwner::bind(const std_msgs::msg::String &msg) {
  std::string payload=msg.data;
  const double tolerance=takeTaskPositionTolerance(payload,proposal_?proposal_->tolerance:task_tolerance_);
  if(!validTaskPositionTolerance(tolerance))return;
  std::istringstream input(payload);
  std::uint64_t stamp;double sx,sy,tx,ty,yaw;char a,b,c,d,e;
  std::string suffix;
  if(!(input>>stamp>>a>>sx>>b>>sy>>c>>tx>>d>>ty>>e>>yaw>>suffix) ||
     a!='|'||b!='|'||c!='|'||d!='|'||e!='|'||suffix!="|shift" || !stamp)return;
  const auto reject=[&] {std_msgs::msg::String m;m.data=std::to_string(stamp)+"|scan_escape_proposal_expired_or_changed";failed_->publish(m);};
  if(proposal_ && proposal_->stamp==stamp)return; // Idempotent action transport.
  if(!proposal_ || proposal_->stamp || state_().busy || state_().other_action || now()-proposal_->created>lease_) {reject();return;}
  const auto &p=*proposal_;
  if(std::abs(tolerance-p.tolerance)>1e-9){reject();return;}
  if(!std::isfinite(sx)||!std::isfinite(sy)||!std::isfinite(tx)||!std::isfinite(ty)||!std::isfinite(yaw)) {reject();return;}
  if((Eigen::Vector2d(sx,sy)-p.origin.head<2>()).norm()>.005 ||
     (Eigen::Vector2d(tx,ty)-p.target.head<2>()).norm()>.005 ||
     std::abs(std::remainder(yaw-p.yaw,2.*M_PI))>.01) {reject();return;}
  proposal_->stamp=stamp;
  // Invalid/expired proposals are canceled with this exact action identity.
  monitor();
  if(proposal_ && proposal_->stamp==stamp)admitted_->publish(msg);
  else reject();
}
void LocalEscapeOwner::finish(const std_msgs::msg::String &msg) {
  if(!proposal_ || !proposal_->stamp)return;
  const auto sep=msg.data.find('|');
  if(msg.data.substr(0,sep)==std::to_string(proposal_->stamp)) {
    if(msg.data.substr(sep+1)!="succeeded") {
      failed_exits_.emplace_back(proposal_->origin,proposal_->target);
      if(failed_exits_.size()>16)failed_exits_.erase(failed_exits_.begin());
    }
    proposal_.reset();
  }
}
void LocalEscapeOwner::monitor() {
  if(!proposal_)return;
  const auto &p=*proposal_;
  if(!p.stamp) {if(now()-p.created>lease_)proposal_.reset();return;}
  const auto state=state_();
  const auto delta=p.target-p.origin;
  const double t=std::clamp((state.position-p.origin).dot(delta)/delta.squaredNorm(),0.,1.);
  const auto projection=p.origin+t*delta;
  const bool safe=!state.busy && state.age>=0. && state.age<=timeout_ && map_->observationAge()>=0. &&
      map_->observationAge()<=timeout_ && now()-p.created<=max_action_time_ &&
      (state.position-projection).head<2>().norm()<=p.tolerance &&
      std::abs(std::remainder(state.yaw-p.yaw,2.*M_PI))<=.25 &&
      map_->escapeCorridor(state.position,p.target,state.yaw,nullptr,&p.certificate);
  if(safe)return;
  std_msgs::msg::String cancel;cancel.data=std::to_string(p.stamp)+"|scan_escape_corridor_unsafe";
  cancel_->publish(cancel);
  ROS_WARN("[SCAN recovery] Canceled action %llu: map/pose/corridor no longer safe",(unsigned long long)p.stamp);
  proposal_.reset();
}
}
