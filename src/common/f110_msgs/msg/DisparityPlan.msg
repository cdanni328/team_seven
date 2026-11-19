std_msgs/Header header

uint8 NONE=0
uint8 SCAN_QUALITY_REJECTED=1
uint8 NO_PASSABLE_GAP=2
uint8 BRAKING_DISTANCE_INSUFFICIENT=3
uint8 STEERING_LIMIT_EXCEEDED=4
uint8 INPUT_UNAVAILABLE=5
uint8 INPUT_STALE=6
uint8 TF_UNAVAILABLE=7
uint8 PATH_HORIZON_INSUFFICIENT=8
uint8 PATH_PROJECTION_FAILED=9
uint8 FORWARD_PROGRESS_VIOLATION=10
uint8 HEADING_MISMATCH=11
uint8 TRACK_BOUND_VIOLATION=12
uint8 INTERNAL_ERROR=13

bool valid
uint8 reason
float64 target_speed
float64 target_steering
float64 target_angle
float64 target_range
float64 control_x_m
float64 control_y_m
f110_msgs/Wpnt[] candidate_path
