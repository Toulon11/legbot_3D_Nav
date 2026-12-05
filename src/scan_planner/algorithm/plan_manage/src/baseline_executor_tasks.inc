// Task transport only; motion math remains the pinned develop baseline.
bool task_activation_required=false;
double task_activation_feedback_timeout=.35;
legbot::Subscriber task_navigation_activation_sub;
double task_navigation_activation_at=0.,task_navigation_wait_at=0.;
double taskActivationWall() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
void resetTaskNavigationActivation(){task_navigation_activation_at=task_navigation_wait_at=0.;}
bool taskNavigationActivated() {
  if(!task_activation_required)return true;
  const auto now=taskActivationWall();
  if(task_navigation_activation_at>0. && now-task_navigation_activation_at<=task_activation_feedback_timeout) {
    task_navigation_wait_at=0.;return true;
  }
  if(!task_navigation_wait_at)task_navigation_wait_at=now;
  if(now-task_navigation_wait_at>handoff_timeout)failNavigation("navigation_activation_timeout");
  return false;
}
void initializeTaskNavigationActivation(const legbot::NodeHandle &node,const legbot::NodeHandle &nh) {
  nh.param("navigation_activation_required",task_activation_required,false);
  nh.param("navigation_activation_feedback_timeout",task_activation_feedback_timeout,.35);
  if(!std::isfinite(task_activation_feedback_timeout)||task_activation_feedback_timeout<=0.)
    throw std::invalid_argument("invalid navigation activation feedback timeout");
  task_navigation_activation_sub=node.subscribe<std_msgs::msg::String>("/scan/navigation_activation",10,
    [](std_msgs::msg::String::ConstSharedPtr m){
      const auto expected=std::to_string(latest_goal_time.value.nanoseconds());
      if(have_goal_time && !goal_stop_latched && !navigation_released && m->data==expected)
        task_navigation_activation_at=taskActivationWall();
    });
}
double task_state_period=.05;
legbot::Time task_state_published;
std::uint64_t task_state_goal=0;
bool task_state_seen=false,task_state_stopped=false,task_state_braking=false;
bool taskPhysicalStopped() {
  const double age=(legbot::Time::now()-last_odom_time).toSec();
  return have_odom && age>=0. && age<=odom_timeout &&
    stop_motion.linear_speed<=normal_stop_linear_speed && stop_motion.angular_speed<=normal_stop_angular_speed &&
    std::hypot(last_motion_cmd.linear.x,last_motion_cmd.linear.y)<.001 && std::abs(last_motion_cmd.angular.z)<.001;
}
void publishTaskState() {
  if(!have_odom || task_state_pub.getNumSubscribers()==0)return;
  const auto now=legbot::Time::now();
  const auto goal=have_goal_time?static_cast<std::uint64_t>(latest_goal_time.value.nanoseconds()):0;
  const bool stopped=taskPhysicalStopped(),braking=goal_stop_latched || task_pause_pending;
  const double elapsed=(now-task_state_published).toSec();
  // Periodic values need only match the 20Hz consumers. Ownership/stop transitions
  // are still published in this 100Hz control tick, without waiting for a period.
  if(task_state_seen && goal==task_state_goal && stopped==task_state_stopped && braking==task_state_braking &&
     elapsed>=0. && elapsed<task_state_period)return;
  scan_planner::msg::ExecutionState s;s.header.stamp=now;s.header.frame_id=task_odom_frame;s.pose_stamp=task_pose_stamp;
  s.goal_stamp_ns=goal;s.pose=actual_body_pose;
  s.measured_velocity.x=stop_motion.filtered_velocity.x();s.measured_velocity.y=stop_motion.filtered_velocity.y();s.measured_velocity.z=stop_motion.filtered_velocity.z();
  s.command=last_motion_cmd;s.acceleration.linear.x=motion.acceleration[0];s.acceleration.linear.y=motion.acceleration[1];s.acceleration.angular.z=motion.acceleration[2];
  s.max_speed=motion.limits.speed;s.max_lateral_speed=motion.limits.lateral;s.max_yaw_speed=motion.limits.yaw_speed;
  s.max_acceleration=motion.limits.acceleration;s.max_jerk=motion.limits.jerk;s.max_yaw_acceleration=motion.limits.yaw_acceleration;s.max_yaw_jerk=motion.limits.yaw_jerk;
  s.braking=braking;s.stopped=stopped;s.traj_id=traj_id;s.reference_time=last_nearest_time;
  task_state_pub.publish(s);
  task_state_published=now;task_state_goal=goal;task_state_stopped=stopped;task_state_braking=braking;task_state_seen=true;
}
void taskObservationControl(const std_msgs::msg::String::ConstSharedPtr &m) {
  std::istringstream in(m->data);std::uint64_t id,parent,child;char a,b,c;std::string op;
  if(!(in>>id>>a>>parent>>b>>child>>c>>op)||a!='|'||b!='|'||c!='|'||!id)return;
  const auto ack=[&](const std::string &state){std_msgs::msg::String r;r.data=std::to_string(id)+"|"+state;task_observation_ack.publish(r);};
  if(!task_observation_lease && id==task_retired_observation && (op=="release"||op=="resume")){ack(op);return;}
  if(op=="acquire"||op=="pause") {
    if(id<=task_retired_observation || (task_observation_lease && task_observation_lease!=id))return;
    if(op=="pause" && (!have_goal_time || parent!=std::uint64_t(latest_goal_time.value.nanoseconds()) || goal_ack_sent || execution_failure_sent)){ack("rejected_parent");return;}
    task_observation_lease=id;task_observation_parent=parent;task_observation_heartbeat=legbot::Time::now();
    if(op=="pause" && !navigation_released){task_pause_pending=true;receive_traj=false;}
    if(navigation_released && !turn_active && !reverse_active && !releasing_action && taskPhysicalStopped())ack("ready");
    return;
  }
  if(id!=task_observation_lease || parent!=task_observation_parent)return;
  task_observation_heartbeat=legbot::Time::now();if(op=="hold")return;
  if(op!="release" && op!="resume")return;
  if(turn_active || reverse_active || releasing_action || !taskPhysicalStopped())return;
  if(op=="resume") {
    if(!task_paused || !have_goal_time || parent!=std::uint64_t(latest_goal_time.value.nanoseconds())){ack("rejected_parent");return;}
    navigation_released=false;execution_failure_sent=false;goal_stop_latched=goal_ack_sent=false;receive_traj=false;
    trajectory_not_before=legbot::Time::now();stop_motion.resetDwell();
    std_msgs::msg::String resume;resume.data=std::to_string(parent);task_resume_pub.publish(resume);task_resumed_pub.publish(resume);
  }
  task_observation_lease=task_observation_parent=0;task_pause_pending=task_paused=false;task_retired_observation=std::max(task_retired_observation,id);ack(op);
}
bool tickTaskObservation() {
  if(!task_observation_lease)return false;
  if((legbot::Time::now()-task_observation_heartbeat).toSec()>2.) {
    if(turn_active)finishTurn("observation_owner_lost",false);
    if(reverse_active)finishReverse("observation_owner_lost",false);
    task_observation_lease=task_observation_parent=0;task_pause_pending=task_paused=false;return false;
  }
  if(turn_active || reverse_active || releasing_action)return false;
  geometry_msgs::msg::Twist zero;publishSmooth(zero);
  if(task_pause_pending && taskPhysicalStopped()) {
    task_pause_pending=false;task_paused=true;navigation_released=true;navigation_terminal_stamp=task_observation_parent;
    std_msgs::msg::String ack;ack.data=std::to_string(task_observation_parent);task_suspended_pub.publish(ack);navigation_released_pub.publish(ack);
  }
  return true;
}
