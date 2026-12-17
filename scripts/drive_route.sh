#!/usr/bin/env bash
set -e
usage() {
    echo "Usage: $0 {left_left|left_right|right_left|right_right} {2|2.5|3|3.5|4}" >&2
    exit 2
}
[[ $# == 2 ]] || usage
route=$1
case "$route" in
    left_left|left_right|right_left|right_right) ;;
    *) usage ;;
esac
case "$2" in
    2|2.0) speed=2 ;;
    3|3.0) speed=3 ;;
    4|4.0) speed=4 ;;
    2.5|3.5) speed=$2 ;;
    *) usage ;;
esac
workspace=$(cd "$(dirname "$0")/.." && pwd)
course="$workspace/maps/duct_obstacle_routes/${route}_${speed}mps.zip"
[[ -r "$course" ]] || { echo "코스 파일을 읽을 수 없습니다: $course" >&2; exit 1; }
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
echo "경로 $route · 글로벌 속도 상한 $speed m/s"
exec ros2 launch course_bringup race_launch.py profile:=premapped \
    course_file:="$course" route_speed:="$speed" require_joystick:=true \
    use_slam:=true use_rviz:=false planner_scan_range:=5.5 detour_lookahead:=5.0 \
    detour_corner_extension:=1.8 early_duct_handoff:=true reverse_extra_distance:=0.30
