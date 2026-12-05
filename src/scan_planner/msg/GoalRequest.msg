# One atomic point-to-point command. Omitted tolerance uses the receiver default.
float64 MIN_XY_TOLERANCE=0.05
float64 MAX_XY_TOLERANCE=1.0
geometry_msgs/PoseStamped target
uint64 goal_id
uint64 attempt_id
uint32 waypoint_index
bool has_xy_tolerance
float64 xy_tolerance
# false: reference is prepared by exploration; skip backend path thinning/alignment.
# Local trajectory generation/optimization and safety checks always remain active.
bool preprocess_reference
# Optional continuous reference. Its last point must equal target.position.
# Intermediate points shape one continuous reference task.
# Supplied XY tolerance applies to both planner and original-goal arrival latch.
# Admission resolves an omitted tolerance to the executor's configured default.
# Completion follows the ROS2 f5766f2 controller's original-goal arrival latch;
# the transport forwards its result without a second stop/dwell check.
geometry_msgs/Point[] reference_points
