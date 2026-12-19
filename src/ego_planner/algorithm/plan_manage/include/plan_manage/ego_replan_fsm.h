#ifndef _REBO_REPLAN_FSM_H_
#define _REBO_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <legbot_runtime/runtime.hpp>
#include <std_msgs/msg/empty.hpp>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

#include <legbot_runtime/transforms.hpp>
#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <ego_planner/msg/bspline.hpp>
#include <ego_planner/msg/data_disp.hpp>
#include <ego_planner/msg/task_request.hpp>
#include <ego_planner/msg/task_event.hpp>
#include <std_msgs/msg/string.hpp>
#include <plan_manage/planner_manager.h>
#include <traj_utils/planning_visualization.h>
#include <std_msgs/msg/int16.hpp>

using std::vector;

namespace ego_planner
{

  class EGOReplanFSM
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
    enum TARGET_TYPE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFENCE_PATH = 3
    };

    /* planning utils */
    EGOPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    ego_planner::msg::DataDisp data_disp_;

    /* parameters */
    int target_type_; // 1 mannual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double waypoints_[50][3];
    int waypoint_num_;
    double planning_horizen_, planning_horizen_time_;
    double emergency_time_;
    bool safeContinuation();
    bool keepStandaloneTrajectory();
    std::vector<Eigen::Vector3d> standalone_reference_;
    double stoppingLookahead();
    std::uint64_t trajectory_task_stamp_ = 0;
    double odom_velocity_alpha_, max_odom_speed_, odom_height_offset_;

    /* planning data */
    bool trigger_, have_target_, have_odom_, have_new_target_;
    bool have_filtered_odom_vel_;
    double reference_progress_time_;
    legbot::Time last_odom_stamp_, emergency_start_time_;
    legbot::Time standalone_stop_time_;
    std::string odom_topic;

    std_msgs::msg::Int16 goFlag_;
    legbot::Publisher goFlagPub_;

    FSM_EXEC_STATE exec_state_;
    int continously_called_times_{0};

    legbot_tf::TransformListener tf_listener_;
    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    int current_wp_;

    bool flag_escape_emergency_;

    /* ROS utils */
    legbot::NodeHandle node_;
    legbot::Timer exec_timer_, safety_timer_,go_timer_;
    legbot::Subscriber waypoint_sub_, odom_sub_, path_sub_, standalone_stop_sub_;
    legbot::Publisher replan_pub_, new_pub_, bspline_pub_, data_disp_pub_;

    // Optional task transport. Disabled by default; map and optimizer unchanged.
    bool task_interface_enabled_{false};
    bool standalone_preprocess_reference_{true};
    int task_planning_failures_{0},task_max_planning_failures_{6};
    double task_local_recovery_timeout_{8.0};
    bool task_local_failure_active_{false};
    legbot::Time task_local_failure_since_;
    std::string task_failure_reason_{"ego_local_replan_exhausted"};
    std::uint64_t task_stamp_{0};
    bool task_tolerance_set_{false};
    double task_xy_tolerance_{0.2}, task_z_tolerance_{0.25};
    std::string task_frame_;
    legbot::Subscriber task_sub_, task_cancel_sub_;
    legbot::Publisher task_event_pub_;
    void taskRequestCallback(const ego_planner::msg::TaskRequest::ConstSharedPtr &msg);
    void taskCancelCallback(const std_msgs::msg::String::ConstSharedPtr &msg);
    void taskEvent(std::uint8_t phase, const std::string &reason);
    bool taskArrived() const;

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool callEmergencyStop(Eigen::Vector3d stop_pos);                          // front-end and back-end method
    bool planFromCurrentTraj();

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, EGOReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void planGlobalTrajbyGivenWps();
    void getLocalTarget();


    /* ROS functions */
    void execFSMCallback(const legbot::TimerEvent &e);
    void checkCollisionCallback(const legbot::TimerEvent &e);
    void waypointCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
    void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
    nav_msgs::msg::Path::ConstSharedPtr pending_path_;
  void pathCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg);
  void processReferencePath(const nav_msgs::msg::Path::ConstSharedPtr &msg,bool preprocess);


  public:
    EGOReplanFSM(/* args */)
    {
    }
    ~EGOReplanFSM()
    {
    }

    void init(legbot::NodeHandle &nh);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace ego_planner

#endif
