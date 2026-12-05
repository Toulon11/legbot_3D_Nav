#ifndef _SCAN_REPLAN_FSM_H_
#define _SCAN_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <legbot_runtime/runtime.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <vector>
#include <optional>
#include <cstdint>
#include <std_msgs/msg/string.hpp>
#include <scan_planner/msg/goal_request.hpp>
#include <scan_planner/msg/execution_state.hpp>
#include <plan_manage/local_escape.h>
#include <plan_manage/observation_owner.h>
#include <plan_manage/execution_gateway.h>
#include <visualization_msgs/msg/marker.hpp>

#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <scan_planner/msg/bspline.hpp>
#include <scan_planner/msg/data_disp.hpp>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>

using std::vector;

namespace scan_planner
{

  class SCANReplanFSM
  {

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EMERGENCY_STOP
    };
    enum NAVI_MODE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFERENCE_PATH = 3,
    };

    /* planning utils */
    SCANPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    scan_planner::msg::DataDisp data_disp_;

    std::unique_ptr<LocalEscapeOwner> local_escape_;
    std::unique_ptr<ObservationOwner> observation_owner_;
    std::unique_ptr<ExecutionGateway> execution_gateway_;
    std::optional<scan_planner::msg::ExecutionState> task_execution_;
    legbot::Subscriber task_execution_sub_,task_observation_control_sub_;
    legbot::Time task_pose_at_;
    bool taskStateFresh() const;
    void initTaskExtensions(legbot::NodeHandle&);
    /* parameters */
    int navi_mode_; // 1 manual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double finish_dist_, finish_dist_z_;
    double default_finish_dist_;
    std::vector<Eigen::Vector3d> preset_waypoints_;
    int waypoint_num_;
    double planning_horizon_;
    double emergency_time_;
    double rviz_goal_height_;
    double manual_goal_visual_standing_height_;
    double manual_planning_z_{0.0};
    double manual_goal_initial_z_{0.0};
    Eigen::Vector2d manual_clicked_xy_{Eigen::Vector2d::Zero()};
    double self_inflation_z_up_, self_inflation_z_down_;
    double self_double_cylinder_radius_, self_double_cylinder_offset_;
    double z_projection_weight_;
    bool align_reference_height_to_odom_;
    bool manual_goal_use_message_z_;
    bool odom_twist_in_body_frame_;
    double max_reference_height_alignment_;
    double reference_progress_time_;
    std::string self_inflation_frame_id_;

    /* planning data */
    bool trigger_, have_target_, have_odom_, have_new_target_;
    bool rviz_height_ready_;
    bool go2_execution_frozen_;
    bool enable_fail_safe_, need_hover_stop_;
    FSM_EXEC_STATE exec_state_;
    int continuously_called_times_{0};
    int replan_fail_count_{0};
    int max_replan_fail_count_{1000};
    double replan_retry_delay_{0.5};
    legbot::Time last_freeze_update_time_;
    legbot::Time replan_retry_not_before_;

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    std::vector<Eigen::Vector3d> active_waypoints_;
    int current_wp_;

    bool flag_escape_emergency_;

    /* ROS utils */
    legbot::NodeHandle node_;
    legbot::Timer exec_timer_, safety_timer_;
    legbot::Subscriber goal_sub_, odom_sub_, path_sub_, go2_execution_frozen_sub_;
    legbot::Publisher replan_pub_, new_pub_, bspline_pub_, data_disp_pub_, self_inflation_pub_;

    // Current exploration/action transport only; ROS2 planner decisions stay intact.
    std::uint64_t active_goal_stamp_ns_{0}, completed_goal_stamp_ns_{0};
    std::uint64_t stopping_goal_stamp_ns_{0};
    bool normal_stopping_{false};
    std::optional<scan_planner::msg::GoalRequest> active_execution_request_;
    bool active_goal_failure_sent_{false};
    std::string last_local_replan_failure_;
    std::optional<scan_planner::msg::GoalRequest> pending_request_;
    legbot::Subscriber goal_request_sub_, goal_failure_sub_, goal_complete_sub_, goal_stopping_sub_, goal_resume_sub_;
    legbot::Publisher goal_failure_pub_, goal_tolerance_pub_, planning_failure_detail_pub_;
    void goalRequestCallback(const scan_planner::msg::GoalRequest::ConstSharedPtr &msg);
    void goalFailureCallback(const std_msgs::msg::String::ConstSharedPtr &msg);
    void goalCompleteCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg);
    void goalResumeCallback(const std_msgs::msg::String::ConstSharedPtr &msg);
    void goalStoppingCallback(const std_msgs::msg::String::ConstSharedPtr &msg);
    void publishGoalFailure(const char *reason);

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos);                          // front-end and back-end method
    bool planFromCurrentTraj();
    void setStartStateFromOdomOrCurrentTraj();

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void planGlobalTrajbyGivenWps();
    bool planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints);
    bool planNextWaypoint();
    bool isWaypointSequenceMode() const;
    bool advanceReferencePath();
    bool referenceGoalReached() const;
    bool goalFloorMatches() const;
    bool checkGlobalTargetOccupancy();
    void getLocalTarget();
    void finishProcess();
    void publishSelfInflationMarker();
    double getOdomYaw() const;
    double estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    void updateLocalTrajTimeFreeze();

    /* ROS functions */
    void execFSMCallback(const legbot::TimerEvent &e);
    void checkCollisionCallback(const legbot::TimerEvent &e);
    void rvizGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg);
    void waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
    nav_msgs::msg::Path::ConstSharedPtr pending_path_;
  void pathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
  void processReferencePath(const nav_msgs::msg::Path::ConstSharedPtr &msg,bool preprocess);
    void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
    void go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg);

    bool checkCollision();

  public:
    SCANReplanFSM(/* args */)
    {
    }
    ~SCANReplanFSM()
    {
    }

    void init(legbot::NodeHandle &nh);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace scan_planner

#endif
