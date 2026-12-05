# One bounded observation transaction, owned and serialized by SCAN.
std_msgs/Header header
uint64 request_id
uint64 parent_goal_stamp_ns
string purpose
# Effective XY tolerance supplied by exploration (metres), shared with navigation.
float64 xy_tolerance
# Absolute world headings; intermediate headings never become navigation goals.
float64[] headings
bool full_sweep
bool has_target
geometry_msgs/Point target
float64 dwell
float64 timeout
