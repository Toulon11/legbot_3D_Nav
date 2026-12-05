// Task transport only; normal map, planning, timing and tracking remain develop 332c68b.
bool SCANReplanFSM::taskStateFresh() const {
  if(!task_execution_ || !have_odom_ || task_execution_->header.frame_id!=self_inflation_frame_id_)return false;
  const double pose_age=(legbot::Time::now()-legbot::Time(task_execution_->pose_stamp)).toSec();
  const double age=(legbot::Time::now()-legbot::Time(task_execution_->header.stamp)).toSec();
  return age>=0. && age<=.5 && pose_age>=0. && pose_age<=.5;
}
void SCANReplanFSM::initTaskExtensions(legbot::NodeHandle &nh) {
  bool hierarchical=false;nh.param("hierarchical_execution",hierarchical,false);
  if(hierarchical)execution_gateway_=std::make_unique<ExecutionGateway>(planner_manager_->grid_map_);
  task_execution_sub_=nh.subscribe<msg::ExecutionState>("/scan/execution_state",10,
    [this](msg::ExecutionState::ConstSharedPtr m){task_execution_=*m;});
  task_observation_control_sub_=nh.subscribe<std_msgs::msg::String>("/scan/observation/control",10,
    [this](std_msgs::msg::String::ConstSharedPtr m){
      std::istringstream in(m->data);std::uint64_t id,parent,child;char a,b,c;std::string op;
      if((in>>id>>a>>parent>>b>>child>>c>>op) && a=='|' && b=='|' && c=='|' && op=="pause" &&
          parent==active_goal_stamp_ns_ && !active_goal_failure_sent_) {
        normal_stopping_=true;have_target_=false;trigger_=false;changeFSMExecState(WAIT_TARGET,"OBSERVATION_PAUSE");
      }
    });
  local_escape_=std::make_unique<LocalEscapeOwner>(planner_manager_->grid_map_,[this,hierarchical] {
    const bool stopped=taskStateFresh() && task_execution_->stopped;
    return LocalEscapeOwner::State{have_odom_?odom_pos_:Eigen::Vector3d::Zero(),have_odom_?getOdomYaw():0.,
      have_odom_?(legbot::Time::now()-task_pose_at_).toSec():-1.,
      have_target_ || normal_stopping_ || (observation_owner_ && observation_owner_->active()),
      hierarchical?stopped:true,execution_gateway_ && execution_gateway_->actionActive()};
  });
  observation_owner_=std::make_unique<ObservationOwner>(planner_manager_->grid_map_,[this] {
    const bool fresh=taskStateFresh();
    return ObservationOwner::State{have_odom_?odom_pos_:Eigen::Vector3d::Zero(),have_odom_?getOdomYaw():0.,
      have_odom_?(legbot::Time::now()-task_pose_at_).toSec():-1.,fresh&&task_execution_->stopped,fresh};
  },[this](const ObservationOwner::Result&r) {
    if(!r.parent_goal_stamp_ns || r.parent_goal_stamp_ns!=active_goal_stamp_ns_ || active_goal_failure_sent_)return;
    if(!r.success) {publishGoalFailure("observation_failed");return;}
    normal_stopping_=false;have_target_=true;trigger_=true;replan_fail_count_=0;
    changeFSMExecState(GEN_NEW_TRAJ,"OBSERVATION_RESUME");
  });
}
