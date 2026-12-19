# Sole traj_server command owner's acknowledgement. It is not arrival success.
# The independent evaluator still checks actual velocity, home and dwell.
std_msgs/Header header
builtin_interfaces/Time pose_stamp
bool stop_accepted
bool active_reference
geometry_msgs/Twist command
