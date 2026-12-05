# Executor-owned command state and measured pose. Commands/accelerations are
# body-frame; measured_velocity is world-frame. All belong to goal_stamp_ns.
std_msgs/Header header
# Independent pose time: new command publications cannot refresh stale odometry.
builtin_interfaces/Time pose_stamp
uint64 goal_stamp_ns
geometry_msgs/Pose pose
geometry_msgs/Vector3 measured_velocity
geometry_msgs/Twist command
geometry_msgs/Accel acceleration
float64 max_speed
float64 max_lateral_speed
float64 max_yaw_speed

# Shared bound: body command derivative AND world a = R*(a_body + omega x v_body).
float64 max_acceleration
float64 max_jerk
float64 max_yaw_acceleration
float64 max_yaw_jerk
bool braking
bool stopped
int64 traj_id
float64 reference_time

# The shared command preview is limiting translation for the final goal.
bool terminal_limited
