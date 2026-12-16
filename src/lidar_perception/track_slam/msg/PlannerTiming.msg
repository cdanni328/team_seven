# Header stamp is the planner tick. Zero timestamps indicate unavailable inputs.
std_msgs/Header header
builtin_interfaces/Time obstacle_scan
builtin_interfaces/Time map_tf_stamp
builtin_interfaces/Time latest_valid_match_scan
bool inputs_ready
bool odom_fallback
