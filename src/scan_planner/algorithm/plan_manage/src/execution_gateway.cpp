#include <plan_manage/execution_gateway.h>
#include <plan_manage/goal_tolerance.h>
#include <sstream>
#include <cstring>
namespace scan_planner {
namespace {std::string internal(const char *s){return std::string("/scan/executor/")+s;}}
ExecutionGateway::ExecutionGateway(GridMap::Ptr map):map_(std::move(map)) {
  auto node=legbot::node();legbot::NodeHandle nh("~");
  nh.param("recovery/map_timeout",timeout_,1.);nh.param("recovery/action_timeout",action_timeout_,15.);
  if(!std::isfinite(timeout_)||timeout_<=0.||!std::isfinite(action_timeout_)||action_timeout_<=0.)
    throw std::invalid_argument("invalid SCAN execution gateway timeout");
  auto tolerance_pub=node->create_publisher<std_msgs::msg::Float64>(internal("task_xy_tolerance"),rclcpp::QoS(1).transient_local());publishers_.push_back(tolerance_pub);
  subscriptions_.push_back(node->create_subscription<std_msgs::msg::Float64>("/scan/task_xy_tolerance",rclcpp::QoS(1).transient_local(),[this,tolerance_pub](std_msgs::msg::Float64::ConstSharedPtr m){
    if(validTaskPositionTolerance(m->data)){task_tolerance_=m->data;tolerance_pub->publish(*m);}}));
  goals_=node->create_publisher<msg::GoalRequest>(internal("goal_request"),10);
  turn_=node->create_publisher<std_msgs::msg::String>(internal("recovery_turn_request"),10);
  reverse_=node->create_publisher<std_msgs::msg::String>(internal("recovery_reverse_request"),10);
  cancel_=node->create_publisher<std_msgs::msg::String>(internal("recovery_action_cancel"),10);
  failure_=node->create_publisher<std_msgs::msg::String>("/scan/goal_plan_failed",10);
  auto active=node->create_publisher<std_msgs::msg::Bool>("/scan/task_active",rclcpp::QoS(1).transient_local());publishers_.push_back(active);
  subscriptions_.push_back(node->create_subscription<std_msgs::msg::Bool>("/exploration/task_active",rclcpp::QoS(1).transient_local(),
      [active](std_msgs::msg::Bool::ConstSharedPtr m){active->publish(*m);}));
  subscriptions_.push_back(node->create_subscription<msg::GoalRequest>("/scan/goal_request",10,[this](msg::GoalRequest::ConstSharedPtr m){
    if(!validGoalTolerance(*m)||!validGoalReference(*m)) {reject(legbot::Time(m->target.header.stamp).value.nanoseconds(),"scan_invalid_navigation_request");return;}
    goals_->publish(*m);
  }));
  subscriptions_.push_back(node->create_subscription<geometry_msgs::msg::PoseStamped>("/scan/goal",10,[this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m){msg::GoalRequest r;r.target=*m;goals_->publish(r);}));
  subscriptions_.push_back(node->create_subscription<nav_msgs::msg::Path>("/initial_path",rclcpp::QoS(1).transient_local(),[this](nav_msgs::msg::Path::ConstSharedPtr m){
    if(m->poses.empty())return;msg::GoalRequest r;r.target=m->poses.back();r.target.header=m->header;
    for(const auto&p:m->poses)r.reference_points.push_back(p.pose.position);goals_->publish(r);
  }));
  subscriptions_.push_back(node->create_subscription<msg::ExecutionState>(internal("execution_state"),10,[this](msg::ExecutionState::ConstSharedPtr m){state_=*m;}));
  for(bool t:{true,false})subscriptions_.push_back(node->create_subscription<std_msgs::msg::String>(
      t?"/scan/recovery_turn_request":"/scan/recovery_reverse_request",10,[this,t](std_msgs::msg::String::ConstSharedPtr m){action(*m,t);}));
  subscriptions_.push_back(node->create_subscription<std_msgs::msg::String>(internal("recovery_action_state"),10,[this](std_msgs::msg::String::ConstSharedPtr m){
    if(action_ && m->data.rfind(std::to_string(action_->id)+"|finished",0)==0)action_.reset();
  }));
  // Two-way failure transport ignores this node's own public relay publisher,
  // so an executor failure is exposed once without a publish/subscribe loop.
  auto fp=node->create_publisher<std_msgs::msg::String>(internal("goal_plan_failed"),10);publishers_.push_back(fp);
  subscriptions_.push_back(node->create_subscription<std_msgs::msg::String>("/scan/goal_plan_failed",10,[this,fp](std_msgs::msg::String::ConstSharedPtr m,const rclcpp::MessageInfo &info){
    if(*failure_==info.get_rmw_message_info().publisher_gid)return;fp->publish(*m);
  }));
  subscriptions_.push_back(node->create_subscription<std_msgs::msg::String>(internal("goal_plan_failed"),10,[this,fp](std_msgs::msg::String::ConstSharedPtr m,const rclcpp::MessageInfo &info){
    if(*fp==info.get_rmw_message_info().publisher_gid)return;failure_->publish(*m);
  }));
  for(const char *name:{"observation/control","recovery_action_enabled","action_release_permit"})
    relay<std_msgs::msg::String>(std::string("/scan/")+name,internal(name));
  subscriptions_.push_back(node->create_subscription<std_msgs::msg::String>("/scan/recovery_action_cancel",10,[this](std_msgs::msg::String::ConstSharedPtr m){cancel_->publish(*m);}));
  relay<msg::Bspline>("/scan/planning/bspline",internal("planning/bspline"));
  relay<msg::ExecutionState>(internal("execution_state"),"/scan/execution_state");
  relay<msg::GoalRequest>(internal("navigation_admitted"),"/scan/navigation_admitted");
  relay<geometry_msgs::msg::PoseStamped>(internal("goal_completed"),"/scan/goal_completed");
  relay<std_msgs::msg::String>("/scan/navigation_activation",internal("navigation_activation"));
  relay<std_msgs::msg::Bool>(internal("planning/execution_frozen"),"/scan/planning/execution_frozen");
  for(const char *name:{"navigation_released","navigation_stopping","navigation_resume","navigation_suspended","navigation_resumed",
      "observation/control_ack","recovery_turn_result","recovery_reverse_result","recovery_action_state","normal_stop_status","motion_status","goal_tolerance_status"})
    relay<std_msgs::msg::String>(internal(name),std::string("/scan/")+name,20);
  timer_=node->create_wall_timer(std::chrono::milliseconds(50),[this]{monitor();});
}
bool ExecutionGateway::fresh() const {
  if(!state_ || state_->header.frame_id!=map_->frameId())return false;
  const auto &p=state_->pose.position;const auto&q=state_->pose.orientation;
  for(double v:{p.x,p.y,p.z,q.x,q.y,q.z,q.w})if(!std::isfinite(v))return false;
  if(std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1.)>.01)return false;
  const double now=legbot::Time::now().toSec();
  const double age=now-legbot::Time(state_->pose_stamp).toSec(),feedback=now-legbot::Time(state_->header.stamp).toSec();
  return age>=0. && age<=timeout_ && feedback>=0. && feedback<=timeout_ && map_->observationAge()>=0. && map_->observationAge()<=timeout_;
}
void ExecutionGateway::reject(std::uint64_t id,const char *why) {
  if(!id)return;std_msgs::msg::String m;m.data=std::to_string(id)+"|"+why;failure_->publish(m);
}
void ExecutionGateway::action(const std_msgs::msg::String &m,bool turn) {
  std::string payload=m.data;const double tolerance=takeTaskPositionTolerance(payload,task_tolerance_);
  std::istringstream in(payload);std::uint64_t id;char bar;double angle=0.,sx=0.,sy=0.,tx=0.,ty=0.,yaw=0.;std::string suffix;
  if(!(in>>id>>bar)||bar!='|'||!id)return;
  if(!validTaskPositionTolerance(tolerance)){reject(id,"scan_invalid_task_tolerance");return;}
  if(action_) {if(action_->id==id)return;reject(id,"scan_motion_task_busy");return;}
  if(id<=last_action_ || (state_ && id<=state_->goal_stamp_ns)){reject(id,"scan_stale_motion_task");return;}
  if(!fresh() || !state_->stopped) {reject(id,"scan_action_requires_fresh_stopped_state");return;}
  const auto &p=state_->pose.position;const auto&q=state_->pose.orientation;
  const Eigen::Vector3d start(p.x,p.y,p.z);
  const double actual_yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
  Action a{id,turn,start,start,actual_yaw,0.,legbot::Time::now().toSec(),tolerance,{}};
  if(turn) {
    if(!(in>>angle)||!std::isfinite(angle)||std::abs(angle)<.01||std::abs(angle)>2*M_PI){reject(id,"scan_invalid_turn");return;}
    in>>std::ws;if(!in.eof()){reject(id,"scan_invalid_turn");return;}
    // Fixed-angle sweep is checked by SCAN before any physical command.
    const int count=std::max(1,int(std::ceil(std::abs(angle)/.04)));
    for(int i=0;i<=count;++i)if(map_->collisionKind(start,actual_yaw+angle*i/count)){reject(id,"scan_turn_sweep_blocked");return;}
    a.angle=angle;action_=a;last_action_=id;turn_->publish(m);
  } else {
    char b,c,d,e;
    if(!(in>>sx>>b>>sy>>c>>tx>>d>>ty>>e>>yaw)||b!='|'||c!='|'||d!='|'||e!='|' ||
       !std::isfinite(sx)||!std::isfinite(sy)||!std::isfinite(tx)||!std::isfinite(ty)||!std::isfinite(yaw)) {reject(id,"scan_invalid_escape");return;}
    in>>suffix;in>>std::ws;
    if((!suffix.empty()&&suffix!="|shift")||!in.eof()){reject(id,"scan_invalid_escape");return;}
    a.target=Eigen::Vector3d(tx,ty,start.z());
    const double length=(a.target-start).head<2>().norm();
    if((start.head<2>()-Eigen::Vector2d(sx,sy)).norm()>tolerance || std::abs(std::remainder(yaw-actual_yaw,2*M_PI))>.1 ||
       length<.20-1e-6 || length>.60+1e-6 || !map_->escapeCorridor(start,a.target,actual_yaw,nullptr,nullptr,&a.certificate)) {
      reject(id,"scan_escape_corridor_blocked");return;
    }
    action_=a;last_action_=id;reverse_->publish(m);
  }
}
void ExecutionGateway::monitor() {
  if(!action_)return;const auto &a=*action_;
  bool safe=fresh() && legbot::Time::now().toSec()-a.began<=action_timeout_;
  if(safe) {
    const auto&p=state_->pose.position;const auto&q=state_->pose.orientation;
    Eigen::Vector3d pos(p.x,p.y,p.z);double yaw=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
    if(a.turn) {
      const double left=std::abs(a.angle)>=2*M_PI-.02?a.angle:std::remainder(a.yaw+a.angle-yaw,2*M_PI);
      const int steps=std::max(1,int(std::ceil(std::abs(left)/.04)));
      safe=(pos-a.start).head<2>().norm()<=a.tolerance;
      for(int i=0;safe && i<=steps;++i)safe=map_->collisionKind(pos,yaw+left*i/steps)==0;
    } else safe=map_->escapeCorridor(pos,a.target,yaw,nullptr,&a.certificate);
  }
  if(safe)return;
  std_msgs::msg::String m;m.data=std::to_string(a.id)+"|scan_action_safety_lost";cancel_->publish(m);
  // Retain ownership until executor reports finished; cancellation is not release.
}
}
