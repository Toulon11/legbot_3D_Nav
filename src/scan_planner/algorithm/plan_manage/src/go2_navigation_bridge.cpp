// Task protocol conversion around the ROS2 f5766f2 planner.
#include <plan_manage/scan_replan_fsm.h>
#include <plan_manage/goal_tolerance.h>
namespace scan_planner {
void SCANReplanFSM::goalResumeCallback(const std_msgs::msg::String::ConstSharedPtr &msg) {
  if(!msg || msg->data!=std::to_string(active_goal_stamp_ns_) || !normal_stopping_ || active_goal_failure_sent_)return;
  normal_stopping_=false;have_target_=true;trigger_=true;replan_fail_count_=0;
  if(planner_manager_->global_data_.global_duration_<=0. && active_execution_request_) {
    rvizGoalCallback(std::make_shared<geometry_msgs::msg::PoseStamped>(active_execution_request_->target));
  } else changeFSMExecState(REPLAN_TRAJ,"EXECUTOR_PROGRESS_REPLAN");
}
void SCANReplanFSM::goalStoppingCallback(const std_msgs::msg::String::ConstSharedPtr &msg) {
  if(!msg)return;
  std::uint64_t stamp=0;
  try {std::size_t used=0;stamp=std::stoull(msg->data,&used);if(used!=msg->data.size() || !stamp)return;}
  catch(const std::exception&) {return;}
  stopping_goal_stamp_ns_=std::max(stopping_goal_stamp_ns_,stamp);
  if(pending_request_ && legbot::Time(pending_request_->target.header.stamp).value.nanoseconds()==static_cast<std::int64_t>(stamp))pending_request_.reset();
  if(stamp!=active_goal_stamp_ns_)return;
  // The executor still owns navigation and is draining its last command.
  // Retire obsolete replan work, but do not publish a completion or release.
  normal_stopping_=true;
  have_target_=false;trigger_=false;replan_fail_count_=0;
  changeFSMExecState(WAIT_TARGET,"EXECUTOR_NORMAL_STOPPING");
}
void SCANReplanFSM::goalRequestCallback(const scan_planner::msg::GoalRequest::ConstSharedPtr &msg) {
  if(!msg)return;
  if(observation_owner_ && observation_owner_->blocksNavigation()) {pending_request_=*msg;return;}
  const auto &target=msg->target;
  const auto stamp=static_cast<std::uint64_t>(target.header.stamp.sec)*1000000000ULL+target.header.stamp.nanosec;
  if(!stamp || stamp<=active_goal_stamp_ns_ || stamp<=completed_goal_stamp_ns_ || stamp<=stopping_goal_stamp_ns_)return;
  if(!have_odom_) {
    if(!pending_request_ || legbot::Time(pending_request_->target.header.stamp)<legbot::Time(target.header.stamp))pending_request_=*msg;
    return;
  }
  active_goal_stamp_ns_=stamp;active_goal_failure_sent_=false;normal_stopping_=false;
  last_local_replan_failure_.clear();
  if(!validGoalTolerance(*msg)) {publishGoalFailure("invalid_goal_tolerance");return;}
  finish_dist_=msg->has_xy_tolerance?msg->xy_tolerance:default_finish_dist_;
  ROS_INFO("[SCANReplanFSM] admitted goal %llu XY tolerance %.3fm",static_cast<unsigned long long>(stamp),finish_dist_);
  std_msgs::msg::String tolerance_status;
  tolerance_status.data=goalToleranceStatus(*msg,"planner","admitted",finish_dist_);
  goal_tolerance_pub_.publish(tolerance_status);
  if(!validGoalReference(*msg)) {publishGoalFailure("invalid_goal_reference");return;}
  active_execution_request_=*msg;
  // A task already in its arrival region can park without manufacturing a
  // zero-length polynomial. Only the executor may acknowledge completion.
  if(msg->reference_points.empty() &&
      (odom_pos_.head<2>()-Eigen::Vector2d(target.pose.position.x,target.pose.position.y)).norm()<=finish_dist_ &&
      (!manual_goal_use_message_z_ || std::abs(odom_pos_.z()-target.pose.position.z)<=finish_dist_z_)) {
    end_pt_=Eigen::Vector3d(target.pose.position.x,target.pose.position.y,target.pose.position.z);
    planner_manager_->global_data_.global_duration_=0.;
    have_target_=false;trigger_=false;changeFSMExecState(WAIT_TARGET,"EXECUTOR_NEARBY_PARK");return;
  }
  if(msg->reference_points.empty()) {
    navi_mode_=NAVI_MODE::MANUAL_TARGET;
    rvizGoalCallback(std::make_shared<geometry_msgs::msg::PoseStamped>(target));
  } else {
    navi_mode_=NAVI_MODE::REFERENCE_PATH;
    auto path=std::make_shared<nav_msgs::msg::Path>();path->header=target.header;
    for(const auto &p:msg->reference_points) {
      geometry_msgs::msg::PoseStamped pose;pose.header=target.header;pose.pose.position=p;pose.pose.orientation.w=1.;path->poses.push_back(pose);
    }
    processReferencePath(path,msg->preprocess_reference);
  }
}
void SCANReplanFSM::publishGoalFailure(const char *reason) {
  if(!active_goal_stamp_ns_ || active_goal_failure_sent_)return;
  active_goal_failure_sent_=true;
  std_msgs::msg::String result;result.data=std::to_string(active_goal_stamp_ns_)+"|"+reason;
  goal_failure_pub_.publish(result);
}
void SCANReplanFSM::goalFailureCallback(const std_msgs::msg::String::ConstSharedPtr &msg) {
  if(!msg || msg->data.substr(0,msg->data.find('|'))!=std::to_string(active_goal_stamp_ns_))return;
  active_goal_failure_sent_=true;have_target_=false;trigger_=false;normal_stopping_=false;
  changeFSMExecState(WAIT_TARGET,"MATCHED_EXECUTION_FAILURE");
}
void SCANReplanFSM::goalCompleteCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg) {
  if(!msg)return;
  const auto stamp=legbot::Time(msg->header.stamp).value.nanoseconds();
  if(stamp<=0)return;
  completed_goal_stamp_ns_=std::max(completed_goal_stamp_ns_,static_cast<std::uint64_t>(stamp));
  if(pending_request_ && legbot::Time(pending_request_->target.header.stamp).value.nanoseconds()==stamp)pending_request_.reset();
  // A nearby task can finish before the admitted request callback arrives.
  // Remember the terminal identity so reordered admission cannot restart it.
  if(stamp!=static_cast<std::int64_t>(active_goal_stamp_ns_))return;
  // The GO2 executor completed its latched arrival and continuous stop.
  // Stop producing superseded splines; no additional distance/stop decision.
  have_target_=false;trigger_=false;normal_stopping_=false;
  changeFSMExecState(WAIT_TARGET,"ROS2_EXECUTOR_COMPLETED");
}
}
