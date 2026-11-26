# track_slam

`course_bringup/slam_launch.py` launches this node. The node builds Karto from
the vendored source and uses Ceres for the first-lap pose graph optimization.

- During mapping, timestamped `/scan_fused` and odometry TF produce keyframes,
  `/map`, and `map → odom`.
- `/lap=1` opens a short window for matching against the start keyframes. The
  node accepts a candidate only after checking travel distance, return position
  and heading, scan response, and the optimized poses.
- An accepted closure freezes the map. The final `/map` and
  `/track_slam/reference` carry the same timestamp. If closure validation
  times out, the node freezes the draft map and the car stays in reactive driving.
- After freezing, each scan matches against nearby fixed keyframes. The
  matcher covariance weights the correction to the odom prediction. Poorly
  observed directions keep the predicted motion, with a stronger odom prior
  along the vehicle's heading than across it. `/track_slam/localization_ok`
  reports whether the current scan passed the matching and correction checks.

Settings are in `config/track_slam.yaml`. Smaller
`localization_odom_*_stddev` values increase odom trust in that direction.
These are local fusion weights. The upstream version and notices
are in `vendor/karto_sdk`.
