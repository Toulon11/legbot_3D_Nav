#include <plan_manage/observation_owner.h>
#include <sstream>
#include <iomanip>
#include <cmath>
namespace scan_planner {
ObservationOwner::ObservationOwner(GridMap::Ptr map,std::function<State()> state,std::function<void(const Result&)> done)
 :map_(std::move(map)),state_(std::move(state)),done_(std::move(done)) {
  legbot::NodeHandle nh("~");
  nh.param("observation/dwell",dwell_,.5);nh.param("observation/timeout",timeout_,60.);
  nh.param("observation/sensor_timeout",sensor_timeout_,.5);nh.param("observation/stop_timeout",stop_timeout_,12.);
  nh.param("observation/sweep",sweep_,.35);
  for(double v:{dwell_,timeout_,sensor_timeout_,stop_timeout_,sweep_})
    if(!std::isfinite(v)||v<=0.)throw std::invalid_argument("invalid SCAN observation limits");
  auto node=legbot::node();
  tolerance_sub_=node->create_subscription<std_msgs::msg::Float64>("/scan/task_xy_tolerance",rclcpp::QoS(1).transient_local(),
    [this](std_msgs::msg::Float64::ConstSharedPtr m){if(validTaskPositionTolerance(m->data))task_tolerance_=m->data;});
  goal_sub_=node->create_subscription<msg::GoalRequest>("/scan/goal_request",10,[this](msg::GoalRequest::ConstSharedPtr m){
    if(m->has_xy_tolerance && validTaskPositionTolerance(m->xy_tolerance)){goals_.push_back(*m);if(goals_.size()>32)goals_.pop_front();}});
  result_pub_=node->create_publisher<Result>("/scan/observation/result",rclcpp::QoS(16).transient_local());
  status_pub_=node->create_publisher<std_msgs::msg::String>("/scan/observation/status",rclcpp::QoS(1).transient_local());
  control_pub_=node->create_publisher<std_msgs::msg::String>("/scan/observation/control",10);
  turn_pub_=node->create_publisher<std_msgs::msg::String>("/scan/recovery_turn_request",10);
  cancel_pub_=node->create_publisher<std_msgs::msg::String>("/scan/recovery_action_cancel",10);
  request_sub_=node->create_subscription<Request>("/scan/observation/request",10,[this](Request::ConstSharedPtr r){start(*r);});
  cancel_sub_=node->create_subscription<std_msgs::msg::String>("/scan/observation/cancel",10,[this](std_msgs::msg::String::ConstSharedPtr r){
    if(task_ && r->data==std::to_string(task_->request.request_id))abort("cancelled");});
  ack_sub_=node->create_subscription<std_msgs::msg::String>("/scan/observation/control_ack",10,[this](std_msgs::msg::String::ConstSharedPtr m){
    if(!task_)return;const auto p=std::to_string(task_->request.request_id)+"|";
    if(m->data.rfind(p,0)!=0)return;const auto s=m->data.substr(p.size());
    if((task_->phase=="acquire" && s=="ready") ||
       ((task_->phase=="release" || task_->phase=="resume") && s==task_->phase))task_->control_ready=true;
    if(s=="rejected_parent") {if(task_->phase=="acquire")finish("observation_parent_mismatch",false);else {task_->failure="observation_parent_mismatch";phase("release");}}});
  action_sub_=node->create_subscription<std_msgs::msg::String>("/scan/recovery_action_state",10,[this](std_msgs::msg::String::ConstSharedPtr m){
    if(!task_ || !task_->action)return;const auto p=std::to_string(task_->action)+"|finished";
    if(m->data==p || m->data.rfind(p+"|",0)==0)task_->action_finished=true;
    if(m->data.rfind(std::to_string(task_->action)+"|accepted",0)==0)task_->action_accepted=true;});
  failure_sub_=node->create_subscription<std_msgs::msg::String>("/scan/goal_plan_failed",10,[this](std_msgs::msg::String::ConstSharedPtr m){
    if(task_ && task_->action && m->data.rfind(std::to_string(task_->action)+"|",0)==0)
      abort(m->data.substr(m->data.find('|')+1));});
  timer_=node->create_wall_timer(std::chrono::milliseconds(50),[this]{tick();});
}
bool ObservationOwner::start(Request r,bool automatic) {
  if(!r.request_id)return false;
  for(const auto &v:history_)if(v.request_id==r.request_id){result_pub_->publish(v);return false;}
  if(task_) {
    if(task_->request.request_id==r.request_id)return true;
    Result v;v.request_id=r.request_id;v.parent_goal_stamp_ns=r.parent_goal_stamp_ns;v.reason="observation_busy";result_pub_->publish(v);return false;
  }
  const auto reject=[&](const char *reason){Result v;v.request_id=r.request_id;v.parent_goal_stamp_ns=r.parent_goal_stamp_ns;v.reason=reason;result_pub_->publish(v);return false;};
  if(r.request_id<=last_request_)return reject("observation_stale_request");
  if(r.header.frame_id!=map_->frameId() || r.headings.size()>16 ||
     !std::all_of(r.headings.begin(),r.headings.end(),[](double x){return std::isfinite(x);}) ||
     !std::isfinite(r.dwell)||r.dwell<0. || !std::isfinite(r.timeout)||r.timeout<0. ||
     (r.has_target && (!std::isfinite(r.target.x)||!std::isfinite(r.target.y)||!std::isfinite(r.target.z))))return reject("observation_invalid_request");
  if((automatic || r.parent_goal_stamp_ns) && r.xy_tolerance==0.) {
    r.xy_tolerance=task_tolerance_;
    for(const auto &g:goals_)if(std::uint64_t(legbot::Time(g.target.header.stamp).value.nanoseconds())==r.parent_goal_stamp_ns)r.xy_tolerance=g.xy_tolerance;
  }
  if(!validTaskPositionTolerance(r.xy_tolerance))return reject("observation_invalid_task_tolerance");
  const auto s=state_();
  if(r.headings.empty()) {
    const double center=r.has_target?std::atan2(r.target.y-s.position.y(),r.target.x-s.position.x()):s.yaw;
    r.headings={center-sweep_,center+sweep_,center};
  }
  r.dwell=r.dwell>0.?r.dwell:dwell_;r.timeout=r.timeout>0.?std::min(r.timeout,timeout_):timeout_;
  automatic=automatic || r.parent_goal_stamp_ns!=0;
  last_request_=r.request_id;Task t;t.request=std::move(r);t.automatic=automatic;t.began=t.phase_at=now();t.origin=s.position;
  task_=std::move(t);control(automatic?"pause":"acquire");return true;
}
void ObservationOwner::phase(const std::string &s) {if(task_){task_->phase=s;task_->phase_at=now();task_->sent=0.;task_->control_ready=false;}}
void ObservationOwner::control(const char *command,std::uint64_t action) {
  if(!task_)return;std_msgs::msg::String m;m.data=std::to_string(task_->request.request_id)+"|"+
      std::to_string(task_->request.parent_goal_stamp_ns)+"|"+std::to_string(action)+"|"+command;control_pub_->publish(m);
}
bool ObservationOwner::turnSafe(const State &s,double angle) const {
  if(map_->observationAge()<0. || map_->observationAge()>sensor_timeout_) {
    ROS_WARN("[SCAN observation] turn map stale age=%.3f limit=%.3f",map_->observationAge(),sensor_timeout_);return false;
  }
  const int steps=std::max(1,int(std::ceil(std::abs(angle)/.02)));
  for(int i=0;i<=steps;++i)if(const auto kind=map_->collisionKind(s.position,s.yaw+angle*i/steps)) {
    ROS_WARN("[SCAN observation] sweep blocked kind=%u position=(%.3f,%.3f,%.3f) yaw=%.3f angle=%.3f",
        kind,s.position.x(),s.position.y(),s.position.z(),s.yaw,angle);return false;
  }
  return true;
}
void ObservationOwner::abort(const std::string &reason) {
  if(!task_ || task_->phase=="release" || task_->phase=="resume")return;
  if(task_->failure.empty())task_->failure=reason;
  if(task_->action && !task_->action_finished) {
    std_msgs::msg::String m;m.data=std::to_string(task_->action);cancel_pub_->publish(m);phase("cancel_action");
  } else phase("release");
}
void ObservationOwner::finish(const std::string &reason,bool success) {
  if(!task_)return;const auto t=*task_;Result v;v.header.frame_id=map_->frameId();v.header.stamp=legbot::Time::now();
  v.request_id=t.request.request_id;v.parent_goal_stamp_ns=t.request.parent_goal_stamp_ns;
  v.success=success;v.action_completed=success;v.fresh_observation=success && map_->observationAge()>=0. && map_->observationAge()<=sensor_timeout_;
  v.views_completed=t.views;v.coverage=t.coverage;v.reason=reason;
  if(t.request.has_target){v.collision_kind=map_->collisionKind({t.request.target.x,t.request.target.y,t.request.target.z},state_().yaw);v.target_clear=!v.collision_kind;}
  history_.push_back(v);if(history_.size()>32)history_.pop_front();task_.reset();result_pub_->publish(v);
  if(t.automatic)done_(v);
}
void ObservationOwner::tick() {
  if(!task_)return;auto &t=*task_;auto s=state_();const double current=now();
  std_msgs::msg::String status;std::ostringstream out;out<<"{\"request_id\":"<<t.request.request_id<<",\"parent_goal_stamp_ns\":"<<t.request.parent_goal_stamp_ns<<",\"phase\":"<<std::quoted(t.phase)<<",\"views_completed\":"<<t.views<<",\"automatic\":"<<(t.automatic?"true":"false")<<'}';status.data=out.str();status_pub_->publish(status);
  if(current-t.began>t.request.timeout && t.failure.empty())abort("observation_timeout");
  if(!s.fresh || s.pose_age<0. || s.pose_age>sensor_timeout_) {abort("observation_pose_stale");}
  // Keep exclusive execution ownership alive across every observation phase.
  if(current-t.sent>=.1) {
    control(t.phase=="acquire"?(t.automatic?"pause":"acquire"):t.phase=="resume"?"resume":t.phase=="release"?"release":"hold",t.action);t.sent=current;
  }
  if(t.phase=="release" || t.phase=="resume") {
    if(t.control_ready)finish(t.failure.empty()?"scan_observation_completed":t.failure,t.failure.empty());return;
  }
  if(t.phase=="cancel_action") {
    if(t.action_finished && s.stopped)phase("release");return;
  }
  if(!t.failure.empty())return;
  if(t.phase=="acquire") {
    if(current-t.phase_at>stop_timeout_){abort("observation_stop_timeout");return;}
    if(!t.control_ready || !s.stopped)return;
    t.origin=s.position;phase("next");return;
  }
  if((s.position-t.origin).head<2>().norm()>t.request.xy_tolerance) {abort("observation_position_deviation");return;}
  if(t.phase=="turn") {
    if(!t.action_accepted) {control("hold",t.action);std_msgs::msg::String m;m.data=std::to_string(t.action)+"|"+std::to_string(t.action_angle)+taskPositionToleranceSuffix(t.request.xy_tolerance);turn_pub_->publish(m);}
    if(!turnSafe(s,t.full_turn?2*M_PI:std::remainder(t.target_yaw-s.yaw,2*M_PI))) {abort("observation_turn_blocked");return;}
    if(t.action_finished && s.stopped) {t.action=0;t.sensor_at=current;phase("frames");}
    return;
  }
  if(t.phase=="frames") {
    const double age=map_->observationAge();
    if(current-t.phase_at<t.request.dwell || age<0. || age>sensor_timeout_ || current-age<=t.sensor_at)return;
    ++t.views;phase("next");return;
  }
  if(t.next>=t.request.headings.size() && !t.request.full_sweep) {phase(t.automatic?"resume":"release");return;}
  double angle;
  if(t.next<t.request.headings.size())angle=std::remainder(t.request.headings[t.next++]-s.yaw,2*M_PI);
  else {angle=2*M_PI;t.request.full_sweep=false;}
  if(!turnSafe(s,angle)){abort("observation_need_safe_stance");return;}
  t.coverage=std::max(t.coverage,std::abs(angle));
  if(std::abs(angle)<=.02){t.sensor_at=current;phase("frames");return;}
  t.action=std::max({std::uint64_t(legbot::Time::now().value.nanoseconds()),last_action_+1,t.request.request_id+1});last_action_=t.action;
  t.action_finished=t.action_accepted=false;t.full_turn=std::abs(angle)>M_PI;t.action_angle=angle;t.target_yaw=s.yaw+angle;control("hold",t.action);
  std_msgs::msg::String m;m.data=std::to_string(t.action)+"|"+std::to_string(angle)+taskPositionToleranceSuffix(t.request.xy_tolerance);turn_pub_->publish(m);phase("turn");
}
}
