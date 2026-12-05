int32 order
int64 traj_id
builtin_interfaces/Time start_time

float64[] knots
geometry_msgs/Point[] pos_pts

float64[] yaw_pts
float64 yaw_dt

# Rolling handoff; default false preserves legacy/test trajectory transport.
bool state_connected
uint64 goal_stamp_ns
