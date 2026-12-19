// Optional protocol only. Native map and trajectory optimization stay intact.
void EGOReplanFSM::taskEvent(std::uint8_t phase, const std::string &reason) {
  if (!task_interface_enabled_ || !task_stamp_) return;
  ego_planner::msg::TaskEvent e;e.stamp_ns=task_stamp_;e.phase=phase;e.reason=reason;
  task_event_pub_.publish(e);
}
bool EGOReplanFSM::taskArrived() const {
  return task_tolerance_set_ ?
    (odom_pos_.head<2>()-end_pt_.head<2>()).norm()<=task_xy_tolerance_ &&
      std::abs(odom_pos_.z()-end_pt_.z())<=task_z_tolerance_ :
    (end_pt_-odom_pos_).norm()<0.2;
}
void EGOReplanFSM::taskRequestCallback(const ego_planner::msg::TaskRequest::ConstSharedPtr &m) {
  if(!m || !m->stamp_ns || m->stamp_ns<=task_stamp_)return;
  task_stamp_=m->stamp_ns;task_planning_failures_=0;task_failure_reason_="ego_local_replan_exhausted";
  task_local_failure_active_=false;
  if(!have_odom_ || m->reference.header.frame_id!=task_frame_ || m->reference.poses.empty() ||
     !std::isfinite(m->z_tolerance) || m->z_tolerance<=0. ||
     (m->has_xy_tolerance && (!std::isfinite(m->xy_tolerance) || m->xy_tolerance<=0.))) {
    taskEvent(ego_planner::msg::TaskEvent::FAILED,"invalid_task_request");return;
  }
  for(const auto &p:m->reference.poses)if(!std::isfinite(p.pose.position.x)||
    !std::isfinite(p.pose.position.y)||!std::isfinite(p.pose.position.z)) {
    taskEvent(ego_planner::msg::TaskEvent::FAILED,"invalid_task_reference");return;
  }
  task_tolerance_set_=m->has_xy_tolerance;task_xy_tolerance_=m->xy_tolerance;task_z_tolerance_=m->z_tolerance;
  taskEvent(ego_planner::msg::TaskEvent::ADMITTED,"native_admitted");
  processReferencePath(std::make_shared<nav_msgs::msg::Path>(m->reference),m->preprocess_reference);
}
void EGOReplanFSM::taskCancelCallback(const std_msgs::msg::String::ConstSharedPtr &m) {
  if(!m || m->data!=std::to_string(task_stamp_))return;
  have_target_=false;trigger_=false;pending_path_.reset();
  changeFSMExecState(WAIT_TARGET,"TASK_CANCEL");
  taskEvent(ego_planner::msg::TaskEvent::CANCELLED,"cancelled");
}
