int32 id

float64 s_start
float64 s_end
float64 d_right           # defined as right bound of the obstacle
float64 d_left            # defined as left bound of the obstacle
bool is_actually_a_gap    # used by the frenet planner to choos points through which we want to go
float64 s_center
float64 d_center
float64 size
float64 vs
float64 vd
bool is_static
bool is_visible

# Oriented bounding box from detection (map frame).
# size above stays max(extent_1, extent_2) for backwards compatibility.
float64 theta             # box yaw in the map frame [rad]
float64 extent_1          # box extent along the theta axis [m]
float64 extent_2          # box extent along theta + 90 deg [m]

# Geometry observation quality.  Values are ordered for transport only; tracking
# applies explicit state-transition rules rather than comparing the integers.
uint8 GEOMETRY_UNCONFIRMED=0
uint8 GEOMETRY_PROVISIONAL=1
uint8 GEOMETRY_LINE_PAIR=2
# Tracking-only: anchor geometry confirmed by repeated good OBB observations
# without a line-pair majority.  Detection never publishes this value.
uint8 GEOMETRY_OBSERVED=3
uint8 geometry_type

# LiDAR origin at this measurement stamp (map frame).  Tracking converts this
# together with the raw OBB into odom and uses it only for planning geometry.
float64 lidar_x
float64 lidar_y
bool lidar_position_valid

# Detection-only fixed 0.20 m square pose candidate for a future STATIC track.
# Raw center/theta/extents above remain unchanged.  Tracking consumes this only
# after the motion state is confirmed STATIC.
float64 nominal_center_x
float64 nominal_center_y
float64 nominal_theta
float64 nominal_fit_confidence
bool nominal_fit_valid

# Obstacle center in the odom frame at this measurement stamp, computed from the
# same cluster beams as the map-frame center above.  The map<-odom localization
# correction does not move this position, so motion classification uses it
# instead of the map/Frenet Kalman velocity.
float64 odom_x
float64 odom_y
bool odom_position_valid
