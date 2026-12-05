#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>
#include <chrono>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <legbot_runtime/runtime.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <legbot_runtime/transforms.hpp>

#include "bspline_opt/uniform_bspline.h"
#include <scan_planner/msg/bspline.hpp>
#include <scan_planner/msg/execution_state.hpp>
#include <plan_manage/goal_tolerance.h>
#include <plan_manage/task_position_tolerance.h>
#include <plan_manage/unified_motion.h>
#include <plan_manage/route_progress.h>
#include <plan_manage/normal_stop.h>

namespace
{
std::uint64_t task_observation_lease=0,task_observation_parent=0,task_retired_observation=0;
std::int64_t task_queued_navigation_stamp=0;
bool task_pause_pending=false,task_paused=false;
legbot::Time task_observation_heartbeat;
builtin_interfaces::msg::Time task_pose_stamp;
std::string task_odom_frame;
legbot::Publisher task_state_pub,task_observation_ack,task_suspended_pub,task_resume_pub,task_resumed_pub;
legbot::Subscriber task_observation_sub;

using scan_planner::UniformBspline;

legbot::Publisher cmd_vel_pub;
legbot::Publisher execution_frozen_pub, navigation_admitted_pub, navigation_released_pub;
legbot::Publisher goal_failure_pub, goal_stop_ack_pub, goal_tolerance_pub;
legbot::Publisher navigation_stopping_pub, normal_stop_status_pub, navigation_resume_pub, motion_status_pub;
legbot::Publisher reverse_result_pub, turn_result_pub, recovery_state_pub;
legbot::Subscriber bspline_sub;
legbot::Subscriber odom_sub;
legbot::Subscriber goal_sub, goal_request_sub, path_request_sub;
legbot::Subscriber turn_request_sub, action_cancel_sub, action_enabled_sub;
legbot::Subscriber reverse_request_sub, native_completed_sub, navigation_failure_sub, action_release_sub;
legbot::Timer cmd_timer;

bool receive_traj = false;
bool have_odom = false;
legbot::Time last_odom_time;
std::vector<UniformBspline> traj;
double traj_duration = 0.0;
int traj_id = 0;
legbot::Time latest_goal_time;
legbot::Time latest_traj_start;
bool have_goal_time = false;
bool have_goal_position = false;
bool execution_failure_sent = false;
geometry_msgs::msg::PoseStamped latest_goal_msg;
Eigen::Vector3d latest_goal_pos = Eigen::Vector3d::Zero();

Eigen::Vector3d odom_pos = Eigen::Vector3d::Zero();
double odom_yaw = 0.0;

double time_forward;
double heading_error_threshold;
double kp_pos;
double kp_yaw;
double max_vx;
double max_vy;
double max_vyaw;
double finish_dist;
double default_finish_dist, arrival_boundary_speed;
scan_planner::msg::GoalRequest current_goal_request;
double odom_timeout;
double last_nearest_time=0.;
double finish_dist_z,tracking_z_weight,slope_up_threshold,slope_down_threshold,stair_speed_scale,min_stair_speed;
bool goal_stop_latched=false,goal_ack_sent=false,use_goal_z=false,steer_with_position_error=false;
double rotate_exit_ratio,min_walk_speed,goal_slowdown_distance,turn_slowdown_angle,min_turn_speed_scale;
double cmd_accel_limit,cmd_yaw_accel_limit;
double normal_stop_deceleration, normal_stop_linear_speed, normal_stop_angular_speed;
double normal_stop_stable_seconds, normal_stop_timeout;
double normal_stop_planner_acc;
legbot::Time normal_stop_started;
scan_planner::StopMotionEvidence stop_motion;
scan_planner::UnifiedMotion motion;
scan_planner::RouteProgress route_progress;
double cmd_jerk_limit, cmd_yaw_jerk_limit, reference_lead_distance;
double progress_timeout, progress_min_distance, terminal_brake_margin_ratio;
int progress_max_retries, progress_retries=0;
double reference_time=0., progress_distance=0.;
legbot::Time progress_started, trajectory_not_before, motion_status_time;
Eigen::Vector2d progress_last_position=Eigen::Vector2d::Zero();
bool progress_initialized=false, resume_after_stop=false;
void failNavigation(const std::string &reason);
void resetTaskNavigationActivation();
void publishNormalStopStatus(const char *state);
legbot::Time last_motion_cmd_time;
bool rotate_only=false;
int rotate_direction=0;
geometry_msgs::msg::Pose actual_body_pose;
std::string body_pose_topic;
geometry_msgs::msg::Twist last_motion_cmd;
// Recovery actions own their execution watchdogs. The gait coordinator is the
// only mode publisher; a matching, fresh enable lease gates all action motion.
bool turn_active = false, action_enabled = false;
std::uint64_t turn_stamp = 0, last_action_stamp = 0;
Eigen::Vector2d turn_start = Eigen::Vector2d::Zero();
double turn_angle = 0.0, turn_progress = 0.0;
double turn_speed = 0.35, turn_timeout = 8.0;
legbot::Time turn_started_at, action_requested_at, action_enable_at;
bool action_started = false;

bool reverse_active = false;
std::uint64_t reverse_stamp = 0;
Eigen::Vector2d reverse_start = Eigen::Vector2d::Zero();
Eigen::Vector2d reverse_direction = Eigen::Vector2d::Zero();
bool recovery_shift = false;
double reverse_yaw = 0.0;
double reverse_distance = 0.0;
double reverse_best_progress = 0.0;
legbot::Time reverse_started_at;
legbot::Time reverse_progress_at;
double reverse_speed = 0.12;
double shift_speed = 0.22;
double task_xy_tolerance=std::numeric_limits<double>::quiet_NaN();
 double action_xy_tolerance=std::numeric_limits<double>::quiet_NaN();
 rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr task_tolerance_sub;
 struct ActionStop {std::string reason;bool success;};
 std::optional<ActionStop> action_stop;
// One owner of cmd_vel. Navigation retains ownership through normal stopping.
bool navigation_released = true;
std::uint64_t navigation_terminal_stamp=0, action_parent_stamp=0;
std::optional<scan_planner::msg::GoalRequest> queued_navigation;
std::optional<std_msgs::msg::String> queued_turn,queued_reverse;
struct ActionRelease { std::uint64_t stamp;bool turn;std::string reason;bool success;bool failure_reported=false; };
std::optional<ActionRelease> releasing_action;
legbot::Time release_requested_at;
bool release_timeout_reported=false;
double handoff_timeout=8.;
void acceptGoal(const scan_planner::msg::GoalRequest &request);
void turnRequestCallback(const std_msgs::msg::String::ConstSharedPtr &msg);
void reverseRequestCallback(const std_msgs::msg::String::ConstSharedPtr &msg);


double normalizeAngle(double angle)
{
  while (angle > M_PI)
    angle -= 2.0 * M_PI;
  while (angle < -M_PI)
    angle += 2.0 * M_PI;
  return angle;
}

double clamp(double value, double min_value, double max_value)
{
  return std::max(min_value, std::min(max_value, value));
}

Eigen::Vector2d clampNorm(const Eigen::Vector2d &value, double max_norm)
{
  const double norm = value.norm();
  if (norm <= max_norm || norm < 1e-6)
    return value;
  return value / norm * max_norm;
}

void loadParams(const legbot::NodeHandle &nh)
{
  nh.param("time_forward", time_forward, 0.55);
  nh.param("heading_error_threshold", heading_error_threshold, 1.20);
  nh.param("rotate_exit_ratio", rotate_exit_ratio, 0.75);
  nh.param("kp_pos", kp_pos, 0.90);
  nh.param("kp_yaw", kp_yaw, 1.20);
  nh.param("max_vx", max_vx, 0.50);
  nh.param("max_vy", max_vy, 0.25);
  nh.param("max_vyaw", max_vyaw, 1.00);
  nh.param("finish_dist", finish_dist, 0.25);
  default_finish_dist = finish_dist;
  nh.param("arrival_boundary_speed", arrival_boundary_speed, 0.10);
  if (!std::isfinite(default_finish_dist) ||
      default_finish_dist < scan_planner::msg::GoalRequest::MIN_XY_TOLERANCE ||
      default_finish_dist > scan_planner::msg::GoalRequest::MAX_XY_TOLERANCE ||
      !std::isfinite(arrival_boundary_speed) || arrival_boundary_speed <= 0.0)
    throw std::invalid_argument("finish_dist must be in [0.05,1.0]; arrival_boundary_speed must be finite and positive");
  nh.param("finish_dist_z", finish_dist_z, 0.20);
  nh.param("use_goal_z", use_goal_z, false);
  // A local B-spline spans only one short, monotonic route segment.  Its
  // nearest-point tracker must not inherit the large Z weight used by the
  // global multi-floor projection: PCT reference height is intentionally
  // above the measured base pose and would pin tracking at t=0 on stairs.
  nh.param("tracking_z_weight", tracking_z_weight, 0.0);
  nh.param("steer_with_position_error", steer_with_position_error, false);
  nh.param("odom_timeout", odom_timeout, 0.5);
  nh.param("slope_up_threshold", slope_up_threshold, 0.30);
  nh.param("slope_down_threshold", slope_down_threshold, -0.30);
  nh.param("stair_speed_scale", stair_speed_scale, 1.00);
  nh.param("min_stair_speed", min_stair_speed, 0.30);
  nh.param("min_walk_speed", min_walk_speed, 0.0);
  nh.param("goal_slowdown_distance", goal_slowdown_distance, 0.80);
  nh.param("turn_slowdown_angle", turn_slowdown_angle, 0.30);
  nh.param("min_turn_speed_scale", min_turn_speed_scale, 0.30);
  nh.param("cmd_accel_limit", cmd_accel_limit, 0.75);
  nh.param("cmd_yaw_accel_limit", cmd_yaw_accel_limit, 2.00);
  nh.param("normal_stop_deceleration", normal_stop_deceleration, 0.30);
  nh.param("normal_stop_max_linear_speed", normal_stop_linear_speed, 0.03);
  nh.param("normal_stop_max_angular_speed", normal_stop_angular_speed, 0.10);
  nh.param("normal_stop_stable_seconds", normal_stop_stable_seconds, 0.20);
  nh.param("normal_stop_timeout", normal_stop_timeout, 5.0);
  nh.param("cmd_jerk_limit", cmd_jerk_limit, 1.0);
  nh.param("cmd_yaw_jerk_limit", cmd_yaw_jerk_limit, 4.0);
  nh.param("reference_lead_distance", reference_lead_distance, 0.50);
  nh.param("progress_timeout", progress_timeout, 4.0);
  nh.param("progress_min_distance", progress_min_distance, 0.02);
  nh.param("progress_max_retries", progress_max_retries, 2);
  nh.param("terminal_brake_margin_ratio", terminal_brake_margin_ratio, 0.80);
  nh.param("manager/max_acc", normal_stop_planner_acc, 0.30);
  for (double value : {normal_stop_deceleration, normal_stop_linear_speed,
                       normal_stop_angular_speed, normal_stop_stable_seconds,
                       normal_stop_timeout, normal_stop_planner_acc, cmd_accel_limit, cmd_yaw_accel_limit, odom_timeout,
                       cmd_jerk_limit, cmd_yaw_jerk_limit, reference_lead_distance, progress_timeout, progress_min_distance})
    if (!std::isfinite(value) || value <= 0.0)
      throw std::invalid_argument("normal stop limits, command acceleration and odom timeout must be finite and positive");
  if (normal_stop_timeout <= normal_stop_stable_seconds)
    throw std::invalid_argument("normal_stop_timeout must exceed normal_stop_stable_seconds");
  if(progress_max_retries<0 || !std::isfinite(terminal_brake_margin_ratio) ||
     terminal_brake_margin_ratio<=0. || terminal_brake_margin_ratio>1.)
    throw std::invalid_argument("invalid progress retry count or terminal braking margin");
  // Legacy speed-floor and distance-cap knobs remain parseable, but cannot
  // bypass the one final motion generator.
  min_walk_speed=min_stair_speed=0.;
  legbot::param::param<std::string>("/body_pose_topic", body_pose_topic, std::string("/Odometry_gazebo"));

  max_vyaw = std::min(std::max(max_vyaw, 0.0), 1.0);
  max_vx = std::min(std::max(max_vx, 0.0), 0.75);
  heading_error_threshold = clamp(heading_error_threshold, 0.10, M_PI);
  min_turn_speed_scale = clamp(min_turn_speed_scale, 0.0, 1.0);
  rotate_exit_ratio = clamp(rotate_exit_ratio, 0.0, 1.0);
  motion.limits={max_vx,std::min(max_vy,max_vx),max_vyaw,
      std::min({cmd_accel_limit,normal_stop_planner_acc,normal_stop_deceleration}),
      cmd_jerk_limit,cmd_yaw_accel_limit,cmd_yaw_jerk_limit};

  // This adapter commands a holonomic GO2 interface (linear.x + linear.y).
  // Pointing body yaw at the cross-track correction turns a lateral path
  // correction into a large arc and becomes singular at the final point.
  // Keep accepting the legacy launch argument for command-line compatibility,
  // but do not let an old copied command reactivate that unstable behaviour.
  if (steer_with_position_error)
  {
    ROS_WARN("[scan_go2_cmd_adapter] steer_with_position_error=true is incompatible with "
             "holonomic GO2 tracking; forcing spline-tangent steering.");
    steer_with_position_error = false;
  }
  // Serial GO2 action interface; independent of normal navigation control.
  nh.param("handoff_timeout",handoff_timeout,8.);
  if(!std::isfinite(handoff_timeout) || handoff_timeout<=0.)throw std::invalid_argument("handoff_timeout must be positive");
  nh.param("recovery_reverse_speed",reverse_speed,.12);
  nh.param("recovery_shift_speed",shift_speed,.22);
  nh.param("recovery_turn_speed",turn_speed,.35);
  nh.param("recovery_turn_timeout",turn_timeout,8.);
  reverse_speed=clamp(reverse_speed,.05,.18);shift_speed=clamp(shift_speed,.10,.25);
  turn_speed=clamp(turn_speed,.05,.60);turn_timeout=clamp(turn_timeout,2.,60.);

}

// ROS2 f5766f2 tracking helpers, retained verbatim.
double findNearestTime(UniformBspline &pos_traj, const Eigen::Vector3d &pos,
                       double t_min, double t_max)
{
  t_min = std::max(t_min, 0.0);
  t_max = std::min(t_max, pos_traj.getTimeSum());

  double best_t = t_min;
  double best_dist = std::numeric_limits<double>::max();
  const double step = 0.01;

  for (double t = t_min; t <= t_max + 1e-6; t += step)
  {
    const double tc = std::min(t, t_max);
    const Eigen::Vector3d p = pos_traj.evaluateDeBoorT(tc);
    const double dist_xy = (p.head<2>() - pos.head<2>()).squaredNorm();
    const double dist_z = p.z() - pos.z();
    const double dist = dist_xy + tracking_z_weight * dist_z * dist_z;
    if (dist < best_dist)
    {
      best_dist = dist;
      best_t = tc;
    }
  }

  return best_t;
}

double estimateDesiredYaw(double t_near, double t_look, const Eigen::Vector3d &pos_near,
                          const Eigen::Vector3d &pos_look)
{
  const Eigen::Vector3d vel = traj[1].evaluateDeBoorT(t_look);
  if (vel.head<2>().norm() > 0.08)
    return std::atan2(vel(1), vel(0));

  const Eigen::Vector3d dir = pos_look - pos_near;
  if (dir.head<2>().norm() > 1e-4)
    return std::atan2(dir(1), dir(0));

  return odom_yaw;
}

void publishStop(double vyaw = 0.0)
{
  geometry_msgs::msg::Twist cmd;
  cmd.angular.z = clamp(vyaw, -max_vyaw, max_vyaw);
  cmd_vel_pub.publish(cmd);
  last_motion_cmd = cmd;
  last_motion_cmd_time = legbot::Time::now();
  motion.reset();
}

double approach(double current, double target, double maximum_delta)
{
  return current + clamp(target - current, -maximum_delta, maximum_delta);
}

void publishSmooth(const geometry_msgs::msg::Twist &target, bool = false)
{
  const auto now=legbot::Time::now();
  const double dt=last_motion_cmd_time.isZero()?0.01:(now-last_motion_cmd_time).toSec();
  if(!motion.step({target.linear.x,target.linear.y,target.angular.z},dt)) {
    failNavigation("motion_generation_infeasible");return;
  }
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x=motion.velocity[0];cmd.linear.y=motion.velocity[1];cmd.angular.z=motion.velocity[2];
  // Normalize only numerical residue after the continuous generator reached
  // zero velocity AND acceleration. A terminal receipt requires an actual
  // all-zero published Twist, not just a small-speed comparison.
  if(target.linear.x==0. && target.linear.y==0. && target.angular.z==0. && motion.stopped())
    cmd=geometry_msgs::msg::Twist();
  cmd_vel_pub.publish(cmd);last_motion_cmd=cmd;last_motion_cmd_time=now;
  if((now-motion_status_time).toSec()>=.05) {
    motion_status_time=now;std::ostringstream p;
    p << std::setprecision(17) << "{\"stamp_ns\":" << latest_goal_time.value.nanoseconds()
      << ",\"phase\":\"" << (goal_stop_latched?"braking":"tracking")
      << "\",\"vx\":" << motion.velocity[0] << ",\"vy\":" << motion.velocity[1]
      << ",\"yaw_rate\":" << motion.velocity[2] << ",\"ax\":" << motion.acceleration[0]
      << ",\"ay\":" << motion.acceleration[1] << ",\"yaw_acceleration\":" << motion.acceleration[2]
      << ",\"time\":" << now.toSec()
      << ",\"reference_time\":" << reference_time
      << ",\"retained_previous\":" << (motion.retained_previous?"true":"false") << "}";
    std_msgs::msg::String status;status.data=p.str();motion_status_pub.publish(status);
  }
}

// Action output has its own bounded actuator interface, never navigation shaping.
void publishCommand(const geometry_msgs::msg::Twist &target) {
  auto cmd=target;cmd.linear.x=clamp(cmd.linear.x,-max_vx,max_vx);
  cmd.linear.y=clamp(cmd.linear.y,-max_vy,max_vy);cmd.angular.z=clamp(cmd.angular.z,-max_vyaw,max_vyaw);
  cmd_vel_pub.publish(cmd);last_motion_cmd=cmd;last_motion_cmd_time=legbot::Time::now();
}

void publishExecutionFrozen(bool frozen)
{
  std_msgs::msg::Bool msg;
  msg.data = frozen;
  execution_frozen_pub.publish(msg);
}

void failNavigation(const std::string &reason)
{
  if (execution_failure_sent) return;
  execution_failure_sent = true;
  publishExecutionFrozen(false);
  publishStop();
  const auto &stamp = latest_goal_msg.header.stamp;
  const std::uint64_t stamp_ns = static_cast<std::uint64_t>(stamp.sec) * 1000000000ULL +
                                 stamp.nanosec;
  if (stamp_ns != 0) {
    std_msgs::msg::String failure;
    failure.data = std::to_string(stamp_ns) + "|" + reason;
    goal_failure_pub.publish(failure);
  }
  ROS_WARN("[scan_go2_cmd_adapter] Navigation stopped: %s.", reason.c_str());
}

void publishActionState(std::uint64_t stamp, const std::string &state)
{
  std_msgs::msg::String msg;
  msg.data = std::to_string(stamp) + "|" + state;
  if(action_parent_stamp)msg.data+="|"+std::to_string(action_parent_stamp);
  recovery_state_pub.publish(msg);
}

void beginActionRelease(std::uint64_t stamp,bool turn,const std::string &reason,bool success) {
  if(releasing_action && releasing_action->stamp==stamp)return;
  turn_active=reverse_active=false;action_enabled=action_started=false;
  receive_traj=false;
  publishExecutionFrozen(false);publishStop();
  releasing_action=ActionRelease{stamp,turn,reason,success};
  if(!success) {
    std_msgs::msg::String failure;failure.data=std::to_string(stamp)+"|"+reason;
    releasing_action->failure_reported=true;goal_failure_pub.publish(failure);
  }
  release_requested_at=legbot::Time::now();release_timeout_reported=false;
  publishActionState(stamp,"await_release");
}
void finishTurn(const std::string &reason,bool success) {
  if(turn_active && (!action_stop || (action_stop->success && !success)))action_stop=ActionStop{reason,success};
}
void finishReverse(const std::string &reason,bool success) {
  if(reverse_active && (!action_stop || (action_stop->success && !success)))action_stop=ActionStop{reason,success};
}
void actionReleaseCallback(const std_msgs::msg::String::ConstSharedPtr &msg) {
  if(!msg || !releasing_action || msg->data!=(std::to_string(releasing_action->stamp)+(action_parent_stamp?"|"+std::to_string(action_parent_stamp):"")))return;
  auto result=*releasing_action;releasing_action.reset();
  std_msgs::msg::String event;event.data=std::to_string(result.stamp)+"|"+result.reason;
  publishStop();publishActionState(result.stamp,"finished");
  if(result.success) {if(result.turn)turn_result_pub.publish(event);else reverse_result_pub.publish(event);}
  else if(!result.failure_reported)goal_failure_pub.publish(event);
}
void releaseNavigation(std::uint64_t stamp) {
  if(!have_goal_time || stamp!=static_cast<std::uint64_t>(latest_goal_time.value.nanoseconds()))return;
  if(navigation_released && navigation_terminal_stamp==stamp)return;
  navigation_released=true;navigation_terminal_stamp=stamp;receive_traj=false;
  publishExecutionFrozen(false);publishStop();
  std_msgs::msg::String released;released.data=std::to_string(stamp);navigation_released_pub.publish(released);
}
void nativeCompletedCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg) {
  // Only this executor can finish its normal stop. A premature matching event
  // must not release queued actions while a non-zero command is still draining.
  if(msg && goal_ack_sent)releaseNavigation(static_cast<std::uint64_t>(msg->header.stamp.sec)*1000000000ULL+msg->header.stamp.nanosec);
}
void navigationFailureCallback(const std_msgs::msg::String::ConstSharedPtr &msg) {
  if(!msg)return;const auto sep=msg->data.find('|');if(sep==std::string::npos)return;
  try {std::size_t used=0;auto stamp=std::stoull(msg->data.substr(0,sep),&used);if(used==sep)releaseNavigation(stamp);}catch(const std::exception&){}
}

void reverseRequestCallback(const std_msgs::msg::String::ConstSharedPtr &msg)
{
  if (!msg) return;
  std::string payload=msg->data;
  const double tolerance=scan_planner::takeTaskPositionTolerance(payload,task_xy_tolerance);
  if(!scan_planner::validTaskPositionTolerance(tolerance))return;
  std::istringstream input(payload);
  std::uint64_t stamp = 0;
  double sx = 0.0, sy = 0.0, tx = 0.0, ty = 0.0, yaw = 0.0;
  char a = 0, b = 0, c = 0, d = 0, e = 0;
  if (!(input >> stamp >> a >> sx >> b >> sy >> c >> tx >> d >> ty >> e >> yaw) ||
      a != '|' || b != '|' || c != '|' || d != '|' || e != '|' ||
      stamp == 0 || !std::isfinite(sx) || !std::isfinite(sy) ||
      !std::isfinite(tx) || !std::isfinite(ty) || !std::isfinite(yaw)) return;
  input >> std::ws;
  bool shift=false;
  if (!input.eof()) {
    char separator;
    std::string kind;
    if(!(input >> separator >> kind) || separator!='|' || kind!="shift") return;
    input >> std::ws;
    if(!input.eof()) return;
    shift=true;
  }
  if (stamp <= last_action_stamp ||
      (have_goal_time && stamp < static_cast<std::uint64_t>(latest_goal_time.value.nanoseconds()))) return;
  if(!navigation_released || turn_active || reverse_active || releasing_action) {
    if(stamp<=last_action_stamp)return;
    queued_reverse=*msg;return;
  }
  action_parent_stamp=have_goal_time?static_cast<std::uint64_t>(latest_goal_time.value.nanoseconds()):0;
  last_action_stamp = stamp;
  if (reverse_active) finishReverse("reverse_preempted", false);
  if (turn_active) finishTurn("turn_preempted", false);
  reverse_stamp = stamp;action_xy_tolerance=tolerance;action_stop.reset();
  const Eigen::Vector2d start(sx, sy), target(tx, ty);
  const Eigen::Vector2d rear(-std::cos(yaw), -std::sin(yaw));
  const Eigen::Vector2d displacement = target - start;
  const double planned_distance = shift?displacement.norm():displacement.dot(rear);
  const legbot::Time now = legbot::Time::now();
  if (!have_odom || (now - last_odom_time).toSec() > odom_timeout ||
      (odom_pos.head<2>() - start).norm() > tolerance ||
      std::abs(normalizeAngle(odom_yaw - yaw)) > 0.25 ||
      planned_distance < 0.20-1e-6 || planned_distance > 0.60+1e-6 ||
      (!shift && (displacement - planned_distance * rear).norm() > 0.05)) {
    receive_traj = false;
    execution_failure_sent = true;
    publishExecutionFrozen(false);
    publishStop();
    std_msgs::msg::String failure;
    failure.data = std::to_string(stamp) + (shift?"|shift_request_invalid":"|reverse_request_invalid");
    goal_failure_pub.publish(failure);
    return;
  }
  reverse_start = start;
  reverse_direction = shift?Eigen::Vector2d(displacement/planned_distance):rear;
  recovery_shift=shift;
  reverse_yaw = yaw;
  reverse_distance = planned_distance;
  reverse_best_progress = 0.0;
  reverse_started_at = now;
  reverse_progress_at = now;
  reverse_active = true;
  action_requested_at = now;
  action_enabled = action_started = false;
  publishActionState(stamp, "accepted");
  // The previous spline must not resume after this short recovery manoeuvre.
  receive_traj = false;
  execution_failure_sent = true;
  publishExecutionFrozen(false);
  publishStop();
}

void turnRequestCallback(const std_msgs::msg::String::ConstSharedPtr &msg)
{
  if (!msg) return;
  std::string payload=msg->data;
  const double tolerance=scan_planner::takeTaskPositionTolerance(payload,task_xy_tolerance);
  if(!scan_planner::validTaskPositionTolerance(tolerance))return;
  std::istringstream input(payload);
  std::uint64_t stamp = 0;
  char separator = 0;
  double angle = 0.0;
  if (!(input >> stamp >> separator >> angle) || separator != '|' ||
      stamp == 0 || !std::isfinite(angle)) return;
  input >> std::ws;
  if (!input.eof() || stamp <= last_action_stamp ||
      (have_goal_time && stamp < static_cast<std::uint64_t>(latest_goal_time.value.nanoseconds()))) return;
  if(!navigation_released || turn_active || reverse_active || releasing_action) {
    queued_turn=*msg;return;
  }
  action_parent_stamp=have_goal_time?static_cast<std::uint64_t>(latest_goal_time.value.nanoseconds()):0;
  last_action_stamp = stamp;
  if (reverse_active) finishReverse("reverse_preempted", false);
  if (turn_active) finishTurn("turn_preempted", false);
  turn_stamp = stamp;action_xy_tolerance=tolerance;action_stop.reset();
  turn_active = true;
  receive_traj = false;
  execution_failure_sent = true;
  publishStop();
  const auto now = legbot::Time::now();
  if (!have_odom || (now-last_odom_time).toSec()>odom_timeout ||
      std::abs(angle)<0.01 || std::abs(angle)>2.0*M_PI) {
    finishTurn("turn_request_invalid", false);
    return;
  }
  turn_start = odom_pos.head<2>();
  turn_angle = angle;
  turn_progress = 0.0;
  action_requested_at = now;
  action_enabled = action_started = false;
  publishActionState(stamp, "accepted");
}

void actionEnabledCallback(const std_msgs::msg::String::ConstSharedPtr &msg)
{
  if (!msg) return;
  const auto stamp = turn_active ? turn_stamp : (reverse_active ? reverse_stamp : 0);
  const auto expected=std::to_string(stamp)+(action_parent_stamp?"|"+std::to_string(action_parent_stamp):"");
  if (stamp == 0 || msg->data != expected || !navigation_released ||
      (action_parent_stamp && navigation_terminal_stamp!=action_parent_stamp)) return;
  action_enabled = true;
  action_enable_at = legbot::Time::now();
}

void actionCancelCallback(const std_msgs::msg::String::ConstSharedPtr &msg)
{
  if (!msg) return;
  auto cancelQueued=[&](std::optional<std_msgs::msg::String> &queued,const char *reason) {
    if(!queued)return;
    const auto sep=queued->data.find('|');
    if(queued->data.substr(0,sep)!=msg->data)return;
    std::istringstream cancelled(msg->data);std::uint64_t retired=0;
    if(cancelled>>retired)last_action_stamp=std::max(last_action_stamp,retired);
    queued.reset();std_msgs::msg::String failure;failure.data=msg->data+"|"+reason;
    goal_failure_pub.publish(failure);
  };
  cancelQueued(queued_turn,"turn_cancelled");cancelQueued(queued_reverse,"reverse_cancelled");

  if (turn_active && msg->data.substr(0,msg->data.find('|')) == std::to_string(turn_stamp))
    finishTurn("turn_cancelled", false);
  if (reverse_active && msg->data.substr(0,msg->data.find('|')) == std::to_string(reverse_stamp))
    finishReverse("reverse_cancelled", false);
}

// A coordinator must acknowledge this exact action after activating the gait.
// No motion is published while it is absent or still issuing the mode pulse.
bool recoveryEnabled()
{
  const auto now = legbot::Time::now();
  const auto stamp = turn_active ? turn_stamp : reverse_stamp;
  if (!action_enabled) {
    publishStop();
    publishActionState(stamp, "accepted");
    if ((now-action_requested_at).toSec()>handoff_timeout) {
      if (turn_active) finishTurn("turn_activation_timeout", false);
      else finishReverse("reverse_activation_timeout", false);
    }
    return false;
  }
  if ((now-action_enable_at).toSec()>0.5) {
    if (turn_active) finishTurn("turn_activation_lost", false);
    else finishReverse("reverse_activation_lost", false);
    return false;
  }
  if (!action_started) {
    action_started = true;
    turn_started_at = reverse_started_at = reverse_progress_at = now;
    // Displacement/yaw acquired before gait activation is never progress.
    turn_progress = 0.0;
  }
  return true;
}

void acceptGoal(const scan_planner::msg::GoalRequest &request)
{
  if(task_observation_lease){
    const auto stamp=legbot::Time(request.target.header.stamp).value.nanoseconds();
    if(stamp>0 && (!have_goal_time || stamp>latest_goal_time.value.nanoseconds()) &&
       stamp>static_cast<std::int64_t>(last_action_stamp) && stamp>task_queued_navigation_stamp) {
      queued_navigation=request;task_queued_navigation_stamp=stamp;
    }
    return;
  }
  const auto msg=std::make_shared<geometry_msgs::msg::PoseStamped>(request.target);
  const legbot::Time incoming(msg->header.stamp);
  if(have_goal_time && !incoming.isZero() && incoming.value.nanoseconds() <= latest_goal_time.value.nanoseconds())return;
  // A goal queued during the observation lease predates its later child turns.
  // It was checked when received; only this exact queued identity may cross that fence.
  if (!incoming.isZero() && incoming.value.nanoseconds() <= static_cast<std::int64_t>(last_action_stamp) &&
      incoming.value.nanoseconds()!=task_queued_navigation_stamp) return;
  if(incoming.value.nanoseconds()==task_queued_navigation_stamp)task_queued_navigation_stamp=0;
  if(turn_active || reverse_active || releasing_action || queued_turn || queued_reverse ||
     (goal_stop_latched && !navigation_released)) {
    if(!queued_navigation || incoming.value.nanoseconds()>legbot::Time(queued_navigation->target.header.stamp).value.nanoseconds())queued_navigation=request;
    return;
  }

  latest_goal_time = legbot::Time(msg->header.stamp);
  if (latest_goal_time.isZero())
    latest_goal_time = legbot::Time::now();
  have_goal_time = true;
  latest_goal_pos << msg->pose.position.x, msg->pose.position.y, msg->pose.position.z;
  have_goal_position = latest_goal_pos.allFinite();
  execution_failure_sent = false;
  navigation_released=false;goal_stop_latched=goal_ack_sent=false;rotate_only=false;rotate_direction=0;
  resetTaskNavigationActivation();
  stop_motion.resetDwell();
  progress_retries=0;progress_initialized=false;resume_after_stop=false;
  trajectory_not_before=latest_goal_time;
  latest_goal_msg = *msg;
  latest_goal_msg.header.stamp = latest_goal_time;
  current_goal_request=request;
  current_goal_request.target=latest_goal_msg;
  std::vector<Eigen::Vector2d> route;
  for(const auto &point:request.reference_points)route.emplace_back(point.x,point.y);
  route_progress.reset(route);
  if(have_odom)route_progress.observe(odom_pos.head<2>(),reference_lead_distance);
  if (!scan_planner::validGoalTolerance(request)) {
    execution_failure_sent=true;
    std_msgs::msg::String failure;
    failure.data=std::to_string(latest_goal_time.value.nanoseconds())+"|invalid_goal_tolerance";
    goal_failure_pub.publish(failure);
    releaseNavigation(static_cast<std::uint64_t>(latest_goal_time.value.nanoseconds()));
    return;
  }
  finish_dist=request.has_xy_tolerance?request.xy_tolerance:default_finish_dist;
  if(request.has_xy_tolerance)task_xy_tolerance=request.xy_tolerance;
  // Normalize admission once: the planner receives this same effective radius,
  // even when its configured fallback differs. Omitted tolerances reset per task.
  current_goal_request.has_xy_tolerance=true;
  current_goal_request.xy_tolerance=finish_dist;
  std_msgs::msg::String tolerance_status;
  tolerance_status.data=scan_planner::goalToleranceStatus(request,"executor","admitted",finish_dist);
  goal_tolerance_pub.publish(tolerance_status);
  // A new point can be almost exactly behind the robot. Do not carry the
  // preceding goal's rotate hysteresis/direction into that U-turn.

  // A queued or RViz goal starts a new point-to-point mission.  Never keep
  // driving the preceding B-spline while SCAN is computing (or rejecting)
  // the replacement trajectory.  This also makes an occupied/invalid click
  // fail safe: the quadruped holds position until a fresh B-spline arrives.
  if (latest_traj_start.isZero() || latest_traj_start < latest_goal_time)
  {
    receive_traj = false;
    publishExecutionFrozen(false);
    publishStop();
    ROS_INFO("[scan_go2_cmd_adapter] new goal received; previous trajectory stopped.");
  }
  // The FSM only receives admitted tasks, so it cannot plan concurrently
  // with a queued GO2 action or consume this request before its predecessor.
  navigation_admitted_pub.publish(current_goal_request);
}

void pathRequestCallback(const nav_msgs::msg::Path::ConstSharedPtr &msg) {
  if(!msg || msg->poses.empty())return;
  scan_planner::msg::GoalRequest request;
  request.target=msg->poses.back();request.target.header=msg->header;
  for(const auto &point:msg->poses)request.reference_points.push_back(point.pose.position);
  acceptGoal(request);
}
void goalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg) {
  if(!msg)return;
  scan_planner::msg::GoalRequest request;request.target=*msg;acceptGoal(request);
}
void goalRequestCallback(const scan_planner::msg::GoalRequest::ConstSharedPtr &msg) {
  if(msg)acceptGoal(*msg);
}

void bsplineCallback(const scan_planner::msg::Bspline::ConstSharedPtr &msg)
{
  if (!msg || msg->order <= 0 || msg->pos_pts.size() <= static_cast<size_t>(msg->order) ||
      msg->knots.size() != msg->pos_pts.size() + msg->order + 1)
  {
    ROS_ERROR_THROTTLE(1.0, "[scan_go2_cmd_adapter] Reject malformed B-spline message.");
    return;
  }

  if(task_observation_lease)return;
  const legbot::Time candidate_start(msg->start_time);
  if(execution_failure_sent || navigation_released || goal_stop_latched || turn_active || reverse_active || releasing_action)return;
  if (have_goal_time && (candidate_start.isZero() || candidate_start < trajectory_not_before))
  {
    ROS_WARN("[scan_go2_cmd_adapter] Ignore trajectory older than the latest goal.");
    return;
  }

  Eigen::MatrixXd pos_pts(3, msg->pos_pts.size());
  Eigen::VectorXd knots(msg->knots.size());

  for (size_t i = 0; i < msg->knots.size(); ++i)
  {
    if(!std::isfinite(msg->knots[i]) || (i && msg->knots[i]<msg->knots[i-1]))return;
    knots(i) = msg->knots[i];
  }
  const double candidate_duration=knots(msg->pos_pts.size())-knots(msg->order);
  if(!std::isfinite(candidate_duration) || candidate_duration<=0.)return;
  if(candidate_start.isZero() || !std::isfinite((legbot::Time::now()-candidate_start).toSec()) ||
     (legbot::Time::now()-candidate_start).toSec() >= candidate_duration)return;

  for (size_t i = 0; i < msg->pos_pts.size(); ++i)
  {
    if (!std::isfinite(msg->pos_pts[i].x) || !std::isfinite(msg->pos_pts[i].y) ||
        !std::isfinite(msg->pos_pts[i].z))
    {
      ROS_ERROR_THROTTLE(1.0, "[scan_go2_cmd_adapter] Reject non-finite B-spline control point.");
      return;
    }
    pos_pts(0, i) = msg->pos_pts[i].x;
    pos_pts(1, i) = msg->pos_pts[i].y;
    pos_pts(2, i) = msg->pos_pts[i].z;
  }

  UniformBspline pos_traj(pos_pts, msg->order, 0.1);
  pos_traj.setKnot(knots);

  traj.clear();
  traj.push_back(pos_traj);
  traj.push_back(traj[0].getDerivative());
  traj.push_back(traj[1].getDerivative());

  traj_duration = traj[0].getTimeSum();
  traj_id = msg->traj_id;
  latest_traj_start = candidate_start;
  receive_traj = true;
  last_nearest_time=0.;reference_time=0.;

  ROS_INFO("[scan_go2_cmd_adapter] receive traj %d duration %.3fs", traj_id, traj_duration);
}

void odomCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
{
  const auto &p = msg->pose.pose.position;
  const auto &q = msg->pose.pose.orientation;
  const double q_norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
      !std::isfinite(q_norm) || q_norm < 0.5 || q_norm > 1.5 ||
      std::max({std::abs(p.x), std::abs(p.y), std::abs(p.z)}) > 10000.0)
  {
    ROS_WARN_THROTTLE(1.0, "[scan_go2_cmd_adapter] Reject invalid odometry sample.");
    return;
  }
  task_pose_stamp=msg->header.stamp;task_odom_frame=msg->header.frame_id;
  actual_body_pose=msg->pose.pose;
  stop_motion.observe(legbot::Time(msg->header.stamp).toSec(), legbot::Time::now().toSec(),
      msg->header.frame_id, Eigen::Vector3d(p.x,p.y,p.z),
      Eigen::Quaterniond(q.w,q.x,q.y,q.z), odom_timeout);
  odom_pos(0) = msg->pose.pose.position.x;
  odom_pos(1) = msg->pose.pose.position.y;
  odom_pos(2) = msg->pose.pose.position.z;
  route_progress.observe(odom_pos.head<2>(),reference_lead_distance);
  const double yaw = legbot_tf::getYaw(msg->pose.pose.orientation);
  if (turn_active && action_started) {
    const double delta = normalizeAngle(yaw-odom_yaw);
    // Odometry jumps are not evidence of completing an action.
    if (std::abs(delta)>0.5) finishTurn("turn_odometry_jump", false);
    else turn_progress += delta;
  }
  odom_yaw = yaw;
  have_odom = true;
  last_odom_time = legbot::Time::now();
}

void publishNormalStopStatus(const char *state)
{
  std::ostringstream payload;
  payload << "{\"stamp_ns\":" << latest_goal_time.value.nanoseconds()
          << ",\"state\":\"" << state << "\",\"command_speed\":"
          << std::hypot(last_motion_cmd.linear.x,last_motion_cmd.linear.y)
          << ",\"command_yaw_rate\":" << last_motion_cmd.angular.z;
  if (std::isfinite(stop_motion.linear_speed) && std::isfinite(stop_motion.angular_speed))
    payload << ",\"actual_linear_speed\":" << stop_motion.linear_speed
            << ",\"actual_angular_speed\":" << stop_motion.angular_speed;
  payload << "}";
  std_msgs::msg::String status; status.data = payload.str(); normal_stop_status_pub.publish(status);
}

void beginNormalStop(bool resume)
{
  if(goal_stop_latched)return;
  goal_stop_latched=true;resume_after_stop=resume;
  normal_stop_started=legbot::Time::now();stop_motion.resetDwell();receive_traj=false;
  std_msgs::msg::String event;event.data=std::to_string(latest_goal_time.value.nanoseconds());
  navigation_stopping_pub.publish(event);publishNormalStopStatus(resume?"progress_replan_stopping":"stopping");
}

void resumeNavigation()
{
  resetTaskNavigationActivation();
  if(progress_retries>=progress_max_retries) {
    publishNormalStopStatus("progress_exhausted");
    failNavigation(resume_after_stop?"execution_no_progress":"normal_stop_outside_tolerance");return;
  }
  ++progress_retries;
  goal_stop_latched=false;resume_after_stop=false;receive_traj=false;
  progress_initialized=false;progress_distance=0.;
  trajectory_not_before=legbot::Time::now();
  std_msgs::msg::String event;event.data=std::to_string(latest_goal_time.value.nanoseconds());
  navigation_resume_pub.publish(event);publishNormalStopStatus("replanning");
}

bool forecastFits(const scan_planner::UnifiedMotion::State &v,
                  const scan_planner::UnifiedMotion::State &a,double final_ratio)
{
  scan_planner::UnifiedMotion::Trajectory forecast;
  if(!motion.brakingTrajectory(v,a,forecast))return false;
  const double duration=forecast.get_duration();
  Eigen::Vector2d point=odom_pos.head<2>();double error=0.;
  const double speed_bound=std::max(std::hypot(v[0],v[1]),motion.limits.speed)+motion.limits.acceleration*duration;
  const double yaw_bound=std::max(std::abs(v[2]),motion.limits.yaw_speed)+motion.limits.yaw_acceleration*duration;
  const double lipschitz=motion.limits.acceleration+yaw_bound*speed_bound;
  for(double at=0.;at<duration;at+=.005) {
    const double h=std::min(.005,duration-at);
    scan_planner::UnifiedMotion::State p,velocity,acc;
    forecast.at_time(at+h*.5,p,velocity,acc);
    const double yaw=odom_yaw+p[2],c=std::cos(yaw),s=std::sin(yaw);
    point+=h*Eigen::Vector2d(c*velocity[0]-s*velocity[1],s*velocity[0]+c*velocity[1]);
    // Conservative midpoint integration error from the world-velocity
    // Lipschitz bound, including rotation of body-frame commands.
    error+=lipschitz*h*h*.25;
    if((point-latest_goal_pos.head<2>()).norm()+error>finish_dist)return false;
  }
  return (point-latest_goal_pos.head<2>()).norm()+error<=finish_dist*final_ratio;
}

bool safeToBrake(double)
{
  if(!forecastFits(motion.velocity,motion.acceleration,terminal_brake_margin_ratio))return false;
  const double c=std::cos(odom_yaw),s=std::sin(odom_yaw);
  const auto v=stop_motion.filtered_velocity;
  const scan_planner::UnifiedMotion::State measured{c*v.x()+s*v.y(),-s*v.x()+c*v.y(),stop_motion.filtered_angular_velocity.z()};
  return forecastFits(measured,{},1.0);
}

#include "baseline_executor_tasks.inc"
void cmdCallback(const legbot::TimerEvent &)
{
  publishTaskState();
  if(tickTaskObservation())return;
  if(releasing_action) {
    publishStop();publishActionState(releasing_action->stamp,"await_release");
    if(!release_timeout_reported && (legbot::Time::now()-release_requested_at).toSec()>handoff_timeout) {
      release_timeout_reported=true;
      if(!releasing_action->failure_reported) {
        releasing_action->reason="action_release_timeout";releasing_action->success=false;releasing_action->failure_reported=true;
        std_msgs::msg::String e;e.data=std::to_string(releasing_action->stamp)+"|action_release_timeout";
        goal_failure_pub.publish(e);
      }
    }
    return; // timeout reports failure; it never bypasses the release barrier
  }
  if(navigation_released && !task_observation_lease && !turn_active && !reverse_active) {
    if(queued_turn) {auto m=std::make_shared<std_msgs::msg::String>(*queued_turn);queued_turn.reset();turnRequestCallback(m);}
    else if(queued_reverse) {auto m=std::make_shared<std_msgs::msg::String>(*queued_reverse);queued_reverse.reset();reverseRequestCallback(m);}
    else if(queued_navigation) {auto m=*queued_navigation;queued_navigation.reset();acceptGoal(m);}
  }

  if(action_stop && (turn_active || reverse_active)) {
    geometry_msgs::msg::Twist zero;publishSmooth(zero);
    const auto now=legbot::Time::now();
    const bool command_zero=last_motion_cmd.linear.x==0. && last_motion_cmd.linear.y==0. && last_motion_cmd.angular.z==0.;
    if(have_odom && (now-last_odom_time).toSec()<=odom_timeout && command_zero && motion.stopped() &&
        stop_motion.linear_speed<.06 && stop_motion.angular_speed<.12) {
      auto terminal=*action_stop;action_stop.reset();
      if(terminal.success && reverse_active && (odom_pos.head<2>()-(reverse_start+reverse_distance*reverse_direction)).norm()>action_xy_tolerance)
        terminal={"recovery_stop_outside_tolerance",false};
      beginActionRelease(turn_active?turn_stamp:reverse_stamp,turn_active,terminal.reason,terminal.success);
    }
    return;
  }
  if ((turn_active || reverse_active) && !recoveryEnabled()) return;
  if (turn_active) {
    const auto now = legbot::Time::now();
    if (!have_odom || (now-last_odom_time).toSec()>odom_timeout) {
      finishTurn("turn_odometry_stale", false); return;
    }
    if ((odom_pos.head<2>()-turn_start).norm()>action_xy_tolerance) {
      finishTurn("turn_position_deviation", false); return;
    }
    if (std::copysign(1.0,turn_angle)*turn_progress >= std::abs(turn_angle)-std::min(0.02,0.1*std::abs(turn_angle))) {
      finishTurn("succeeded",true);return;
    }
    if ((now-turn_started_at).toSec()>turn_timeout) {
      finishTurn("turn_timeout", false); return;
    }
    geometry_msgs::msg::Twist cmd;
    cmd.angular.z = std::copysign(std::min(max_vyaw,turn_speed),turn_angle);
    publishExecutionFrozen(true);
    publishSmooth(cmd);
    return;
  }
  if (reverse_active)
  {
    const legbot::Time now = legbot::Time::now();
    if (!have_odom || (now - last_odom_time).toSec() > odom_timeout)
    {
      finishReverse("reverse_odometry_stale", false);
      return;
    }
    const Eigen::Vector2d travelled = odom_pos.head<2>() - reverse_start;
    const double progress = travelled.dot(reverse_direction);
    const Eigen::Vector2d lateral_error=travelled-progress*reverse_direction;
    const double yaw_error = normalizeAngle(reverse_yaw - odom_yaw);
    if (lateral_error.norm() > action_xy_tolerance || std::abs(yaw_error) > 0.30 ||
        progress < (recovery_shift?-.03:-.08))
    {
      finishReverse(recovery_shift?"shift_pose_deviation":"reverse_pose_deviation", false);
      return;
    }
    if ((odom_pos.head<2>()-(reverse_start+reverse_distance*reverse_direction)).norm()<=action_xy_tolerance)
    {
      finishReverse("succeeded",true);return;
    }
    if (progress > reverse_best_progress + 0.01)
    {
      reverse_best_progress = progress;
      reverse_progress_at = now;
    }
    if ((now - reverse_progress_at).toSec() > 3.0 ||
        (now - reverse_started_at).toSec() > 8.0)
    {
      finishReverse(recovery_shift?"shift_no_progress":"reverse_no_progress", false);
      return;
    }
    geometry_msgs::msg::Twist cmd;
    if(recovery_shift) {
      const auto velocity=clampNorm(shift_speed*reverse_direction-lateral_error,shift_speed);
      const double c=std::cos(odom_yaw),s=std::sin(odom_yaw);
      cmd.linear.x=clamp(c*velocity.x()+s*velocity.y(),-max_vx,max_vx);
      cmd.linear.y=clamp(-s*velocity.x()+c*velocity.y(),-max_vy,max_vy);
    } else cmd.linear.x = -std::min(max_vx, reverse_speed);
    cmd.angular.z = clamp(kp_yaw * yaw_error, -0.20, 0.20);
    publishExecutionFrozen(false);
    publishSmooth(cmd);
    return;
  }
  if (execution_failure_sent)
  {
    publishExecutionFrozen(false);
    publishStop();
    return;
  }
  if(navigation_released) {publishExecutionFrozen(false);publishStop();return;}
  if (!have_odom ||
      (legbot::Time::now() - last_odom_time).toSec() > odom_timeout)
  {
    publishExecutionFrozen(false);
    if (goal_stop_latched) {
      publishNormalStopStatus("odometry_stale");
      failNavigation("normal_stop_odometry_stale");
    } else publishStop();
    return;
  }

  // The planner publishes short, repeatedly replaced local splines.  Their
  // endpoint/time is not a reliable indication that the mission goal has
  // been reached.  Latch the stop against the actual /scan/goal instead, so
  // locomotion inertia cannot carry the robot across the tolerance and make
  // the position controller command an equally large reverse step forever.
  double goal_xy_distance = std::numeric_limits<double>::infinity();
  if (have_goal_position)
  {
    goal_xy_distance = (latest_goal_pos.head<2>() - odom_pos.head<2>()).norm();
    // XY decides arrival. Optional Z is a broad same-floor gate, not a
    // precision height target.
    const bool inside_goal =
        goal_xy_distance <= finish_dist &&
        (!use_goal_z || std::abs(latest_goal_pos.z() - odom_pos.z()) <= finish_dist_z);
    bool final_reference=false;
    if(receive_traj)
      final_reference=(traj[0].evaluateDeBoorT(traj_duration).head<2>()-latest_goal_pos.head<2>()).norm()<=finish_dist*.5;
    else final_reference=current_goal_request.reference_points.empty() || route_progress.remaining()<=finish_dist;
    final_reference=final_reference && route_progress.remaining()<=finish_dist;
    if(inside_goal && !goal_stop_latched && final_reference &&
       ((!receive_traj && motion.stopped()) || safeToBrake(goal_xy_distance)))
      beginNormalStop(false);
    if (goal_stop_latched)
    {
      publishExecutionFrozen(false);
      geometry_msgs::msg::Twist zero;
      publishSmooth(zero, true);
      if(execution_failure_sent)return;
      const auto now = legbot::Time::now();
      if ((now - normal_stop_started).toSec() > normal_stop_timeout) {
        publishNormalStopStatus("timeout");
        failNavigation("normal_stop_timeout");
        return;
      }
      const bool command_zero=motion.stopped() &&
          last_motion_cmd.linear.x==0. && last_motion_cmd.linear.y==0. && last_motion_cmd.linear.z==0. &&
          last_motion_cmd.angular.x==0. && last_motion_cmd.angular.y==0. && last_motion_cmd.angular.z==0.;
      const bool settled=stop_motion.settled(now.toSec(), command_zero, odom_timeout,
              normal_stop_linear_speed, normal_stop_angular_speed, normal_stop_stable_seconds);
      // Final arrival is the task tolerance plus a published zero command.
      // Measured settling remains a recovery/replan handoff condition only.
      if (!goal_ack_sent && (resume_after_stop?settled:command_zero))
      {
        if(resume_after_stop || goal_xy_distance>finish_dist ||
           (use_goal_z && std::abs(latest_goal_pos.z()-odom_pos.z())>finish_dist_z)) {
          if(settled)resumeNavigation();
          return;
        }
        goal_ack_sent = true;
        geometry_msgs::msg::PoseStamped ack = latest_goal_msg;
        ack.pose.position.x = odom_pos.x();
        ack.pose.position.y = odom_pos.y();
        ack.pose.position.z = odom_pos.z();
        std_msgs::msg::String tolerance_status;
        tolerance_status.data=scan_planner::goalToleranceStatus(current_goal_request,"executor","completed",finish_dist,
            odom_pos.x(),odom_pos.y(),odom_pos.z(),goal_xy_distance);
        goal_tolerance_pub.publish(tolerance_status);
        publishNormalStopStatus("completed");
        goal_stop_ack_pub.publish(ack);
        releaseNavigation(static_cast<std::uint64_t>(latest_goal_time.value.nanoseconds()));
      }
      return;
    }
  }

  // A goal clicked inside the arrival circle needs no new B-spline, but it
  // still needs a zero-command acknowledgment; the RL mode remains active.
  if (!receive_traj)
  {
    publishExecutionFrozen(false);
    geometry_msgs::msg::Twist zero;publishSmooth(zero);
    if((legbot::Time::now()-trajectory_not_before).toSec()>progress_timeout)beginNormalStop(true);
    return;
  }

  if(!taskNavigationActivated()) {
    publishExecutionFrozen(false);geometry_msgs::msg::Twist zero;publishSmooth(zero);return;
  }
  const double t_near = findNearestTime(traj[0], odom_pos, last_nearest_time, traj_duration);
  last_nearest_time = std::max(last_nearest_time, t_near);
  const double ref_dt=last_motion_cmd_time.isZero()?0.01:
      std::clamp((legbot::Time::now()-last_motion_cmd_time).toSec(),0.,.05);
  const double desired_time=std::min(traj_duration,std::max(t_near,reference_time+ref_dt));
  const auto within_lead=[&](double t) {
    return (traj[0].evaluateDeBoorT(t).head<2>()-odom_pos.head<2>()).norm()<=reference_lead_distance;
  };
  if(within_lead(desired_time))reference_time=desired_time;
  else reference_time=std::max(reference_time,t_near);
  double t_look=std::min(traj_duration,std::max(reference_time,t_near+time_forward));
  if(!within_lead(t_look)) {
    double lo=t_near,hi=t_look;
    for(int i=0;i<12;++i) {const double mid=(lo+hi)*.5;if(within_lead(mid))lo=mid;else hi=mid;}
    t_look=lo;
  }
  const Eigen::Vector3d pos_near = traj[0].evaluateDeBoorT(t_near);
  const Eigen::Vector3d pos_look = traj[0].evaluateDeBoorT(t_look);
  const Eigen::Vector3d vel_look = traj[1].evaluateDeBoorT(t_look);

  const Eigen::Vector3d end_pt = traj[0].evaluateDeBoorT(traj_duration);

  Eigen::Vector2d pos_err = pos_look.head<2>() - odom_pos.head<2>();
  Eigen::Vector2d vel_ff = vel_look.head<2>();
  Eigen::Vector2d vel_world = clampNorm(vel_ff + kp_pos * pos_err, max_vx);

  const bool terminal_approach=have_goal_position &&
      (end_pt.head<2>()-latest_goal_pos.head<2>()).norm()<=finish_dist &&
      goal_xy_distance<reference_lead_distance+finish_dist;
  double yaw_des = estimateDesiredYaw(t_near, t_look, pos_near, pos_look);
  // Position-error steering is useful only during coarse tracking.  Near the
  // final point its direction flips by pi as soon as the robot crosses the
  // target, producing the observed left/right oscillation.  Always retain
  // the stable spline-tangent heading in the terminal approach zone.
  if (steer_with_position_error && !terminal_approach && vel_world.norm() > 0.02)
    yaw_des = std::atan2(vel_world(1), vel_world(0));
  const double yaw_err = normalizeAngle(yaw_des - odom_yaw);
  const double terminal_yaw_scale = 1.0;

  const double abs_yaw_error = std::abs(yaw_err);
  if (terminal_approach)
  {
    rotate_only = false;
    rotate_direction = 0;
  }
  else if (!rotate_only && abs_yaw_error > heading_error_threshold)
  {
    rotate_only = true;
    // At a nearly 180-degree turn, quaternion/odometry noise can move the
    // wrapped error repeatedly between +pi and -pi. Latch one direction for
    // this rotate-in-place phase so the command cannot alternate left/right.
    rotate_direction = yaw_err >= 0.0 ? 1 : -1;
    ROS_INFO("[scan_go2_cmd_adapter] Enter rotate-in-place: yaw_error=%.2f rad, direction=%s.",
             yaw_err, rotate_direction > 0 ? "CCW" : "CW");
  }
  else if (rotate_only && abs_yaw_error < heading_error_threshold * rotate_exit_ratio)
  {
    rotate_only = false;
    rotate_direction = 0;
    ROS_INFO("[scan_go2_cmd_adapter] Exit rotate-in-place: yaw_error=%.2f rad.", yaw_err);
  }

  const double controlled_yaw_error =
      rotate_only && rotate_direction != 0
          ? static_cast<double>(rotate_direction) * abs_yaw_error
          : yaw_err;
  const double vyaw_cmd = clamp(
      kp_yaw * controlled_yaw_error * terminal_yaw_scale, -max_vyaw, max_vyaw);

  // Separate enter/exit thresholds prevent the controller from alternating
  // between rotate-in-place and translation at the same angular boundary.
  if (rotate_only)
  {
    progress_initialized=false;
    publishExecutionFrozen(true);
    // Ramp angular velocity just like translation. The old direct publish
    // jumped between 0 and max yaw rate, which made GO2's learned gait look
    // stuck/jerky at waypoint reversals.
    geometry_msgs::msg::Twist rotate_cmd;
    rotate_cmd.angular.z = vyaw_cmd;
    publishSmooth(rotate_cmd);
    ROS_INFO_THROTTLE(1.0,
                      "[scan_go2_cmd_adapter] Rotating: current=%.2f desired=%.2f "
                      "error=%.2f cmd=%.2f rad/s.",
                      odom_yaw, yaw_des, yaw_err, vyaw_cmd);
    return;
  }

  publishExecutionFrozen(false);

  // A quadruped loses stability when a large translational command is mixed
  // with a sharp heading correction. Reduce translation continuously before
  // the rotate-in-place threshold rather than switching abruptly at it.
  if (heading_error_threshold > turn_slowdown_angle &&
      abs_yaw_error > turn_slowdown_angle)
  {
    const double ratio = clamp(
        (heading_error_threshold - abs_yaw_error) /
            (heading_error_threshold - turn_slowdown_angle),
        0.0, 1.0);
    const double scale = min_turn_speed_scale + (1.0 - min_turn_speed_scale) * ratio;
    vel_world *= scale;
  }

  const auto now=legbot::Time::now();
  if(!progress_initialized) {
    progress_initialized=true;progress_started=now;progress_last_position=odom_pos.head<2>();progress_distance=0.;
  }
  Eigen::Vector2d direction=vel_world;
  if(direction.norm()<1e-6)direction=latest_goal_pos.head<2>()-odom_pos.head<2>();
  if(direction.norm()>1e-6)progress_distance+=(odom_pos.head<2>()-progress_last_position).dot(direction.normalized());
  progress_last_position=odom_pos.head<2>();
  if(progress_distance>=progress_min_distance) {progress_started=now;progress_distance=0.;}
  if(!rotate_only && (goal_xy_distance>finish_dist || route_progress.remaining()>finish_dist) && (now-progress_started).toSec()>progress_timeout) {
    beginNormalStop(true);geometry_msgs::msg::Twist zero;publishSmooth(zero);return;
  }
  const double c = std::cos(odom_yaw);
  const double s = std::sin(odom_yaw);
  geometry_msgs::msg::Twist cmd;
  cmd.linear.x = clamp(c * vel_world(0) + s * vel_world(1), -max_vx, max_vx);
  cmd.linear.y = clamp(-s * vel_world(0) + c * vel_world(1), -max_vy, max_vy);
  cmd.angular.z = vyaw_cmd;
  publishSmooth(cmd);
}
} // namespace

int main(int argc, char **argv)
{
  legbot::init(argc, argv, "scan_go2_cmd_adapter");
  legbot::NodeHandle node;
  legbot::NodeHandle nh("~");

  loadParams(nh);
  initializeTaskNavigationActivation(node,nh);
  nh.param("execution_state_period",task_state_period,.05);
  if(!std::isfinite(task_state_period) || task_state_period<=0. || task_state_period>.25)
    throw std::invalid_argument("execution_state_period must be in (0, 0.25] seconds");
  task_state_pub=node.advertise<scan_planner::msg::ExecutionState>("/scan/execution_state",10);
  task_observation_ack=node.advertise<std_msgs::msg::String>("/scan/observation/control_ack",10);
  task_suspended_pub=node.advertise<std_msgs::msg::String>("/scan/navigation_suspended",10);
  task_resume_pub=node.advertise<std_msgs::msg::String>("/scan/navigation_resume",10);
  task_resumed_pub=node.advertise<std_msgs::msg::String>("/scan/navigation_resumed",10);
  task_observation_sub=node.subscribe("/scan/observation/control",10,taskObservationControl);

  native_completed_sub=node.subscribe("/scan/goal_completed",10,nativeCompletedCallback);
  navigation_failure_sub=node.subscribe("/scan/goal_plan_failed",10,navigationFailureCallback);
  action_release_sub=node.subscribe("/scan/action_release_permit",10,actionReleaseCallback);
  bspline_sub = node.subscribe("/scan/planning/bspline", 10, bsplineCallback,
                               legbot::TransportHints().tcpNoDelay());
  path_request_sub=node.subscribe("/initial_path",10,pathRequestCallback,legbot::TransportHints().transientLocal());
  goal_sub = node.subscribe("/scan/goal", 10, goalCallback,
                            legbot::TransportHints().tcpNoDelay());
  goal_request_sub = node.subscribe("/scan/goal_request",10,goalRequestCallback,
                                     legbot::TransportHints().tcpNoDelay());
  turn_request_sub = node.subscribe("/scan/recovery_turn_request", 10,
                                    turnRequestCallback,
                                    legbot::TransportHints().tcpNoDelay());
  action_cancel_sub = node.subscribe("/scan/recovery_action_cancel", 10,
                                     actionCancelCallback,
                                     legbot::TransportHints().tcpNoDelay());
  action_enabled_sub = node.subscribe("/scan/recovery_action_enabled", 10,
                                      actionEnabledCallback,
                                      legbot::TransportHints().tcpNoDelay());
  reverse_request_sub = node.subscribe("/scan/recovery_reverse_request", 10,
                                       reverseRequestCallback,
                                       legbot::TransportHints().tcpNoDelay());
  odom_sub = node.subscribe(body_pose_topic, 20, odomCallback,
                            legbot::TransportHints().tcpNoDelay());
  cmd_vel_pub = node.advertise<geometry_msgs::msg::Twist>("/cmd_vel", 20);
  navigation_admitted_pub=node.advertise<scan_planner::msg::GoalRequest>("/scan/navigation_admitted",10);
  navigation_released_pub=node.advertise<std_msgs::msg::String>("/scan/navigation_released",10);
  execution_frozen_pub = node.advertise<std_msgs::msg::Bool>("/scan/planning/execution_frozen", 10);
  goal_stop_ack_pub=node.advertise<geometry_msgs::msg::PoseStamped>("/scan/goal_completed",10);
  goal_tolerance_pub=node.advertise<std_msgs::msg::String>("/scan/goal_tolerance_status",10);
  navigation_stopping_pub=node.advertise<std_msgs::msg::String>("/scan/navigation_stopping",10);
  normal_stop_status_pub=node.advertise<std_msgs::msg::String>("/scan/normal_stop_status",10);
  navigation_resume_pub=node.advertise<std_msgs::msg::String>("/scan/navigation_resume",10);
  motion_status_pub=node.advertise<std_msgs::msg::String>("/scan/motion_status",20);
  goal_failure_pub = node.advertise<std_msgs::msg::String>("/scan/goal_plan_failed", 10);
  reverse_result_pub = node.advertise<std_msgs::msg::String>(
      "/scan/recovery_reverse_result", 10);
  turn_result_pub = node.advertise<std_msgs::msg::String>(
      "/scan/recovery_turn_result", 10);
  recovery_state_pub = node.advertise<std_msgs::msg::String>(
      "/scan/recovery_action_state", 10);
  task_tolerance_sub=legbot::node()->create_subscription<std_msgs::msg::Float64>("/scan/task_xy_tolerance",rclcpp::QoS(1).transient_local(),
      [](std_msgs::msg::Float64::ConstSharedPtr m){if(scan_planner::validTaskPositionTolerance(m->data))task_xy_tolerance=m->data;});
  cmd_timer = node.createTimer(legbot::Duration(0.01), cmdCallback);

  ROS_INFO("[scan_go2_cmd_adapter] ready. bspline=/scan/planning/bspline odom=%s",
           body_pose_topic.c_str());

  legbot::spin();

  // Destroy ROS handles while their node/clock still exist. Global handles
  // otherwise outlive the function-local node during process static teardown.
  cmd_timer.stop();
  cmd_timer.handle.reset();
  task_observation_sub.shutdown();
  task_navigation_activation_sub.shutdown();
  task_state_pub.shutdown();
  task_observation_ack.shutdown();
  task_suspended_pub.shutdown();
  task_resume_pub.shutdown();
  task_resumed_pub.shutdown();
  bspline_sub.shutdown();
  path_request_sub.shutdown();
  goal_sub.shutdown();
  goal_request_sub.shutdown();
  native_completed_sub.shutdown();
  navigation_failure_sub.shutdown();
  action_release_sub.shutdown();
  turn_request_sub.shutdown();
  action_cancel_sub.shutdown();
  action_enabled_sub.shutdown();
  reverse_request_sub.shutdown();
  odom_sub.shutdown();
  cmd_vel_pub.shutdown();
  navigation_admitted_pub.shutdown();
  navigation_released_pub.shutdown();
  goal_stop_ack_pub.shutdown();
  goal_tolerance_pub.shutdown();
  navigation_stopping_pub.shutdown();
  normal_stop_status_pub.shutdown();
  navigation_resume_pub.shutdown();
  motion_status_pub.shutdown();
  execution_frozen_pub.shutdown();
  goal_failure_pub.shutdown();
  reverse_result_pub.shutdown();
  turn_result_pub.shutdown();
  recovery_state_pub.shutdown();
  legbot::node().reset();
  return 0;
}
