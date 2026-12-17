#!/usr/bin/env bash
set -e
usage() {
    echo "Usage: drive_route.sh MODE SPEED, or MODE SPEED (e.g. lor 2.5)" >&2
    echo "MODE uses first bend / straight / second bend: two l or r, one o. SPEED: 2, 2.5, 3, 3.5, 4." >&2
    exit 2
}
command_name=${0##*/}
if [[ "$command_name" != drive_route.sh ]]; then
    set -- "$command_name" "$@"
fi
[[ $# == 2 ]] || usage
route=$1
case "$route" in
    [lr][lr]o|[lr]o[lr]|o[lr][lr]) directory=duct_position_routes ;;
    left_left|left_right|right_left|right_right) directory=duct_obstacle_routes ;;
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
course="$workspace/maps/$directory/${route}_${speed}mps.zip"
[[ -r "$course" ]] || { echo "코스 파일을 읽을 수 없습니다: $course" >&2; exit 1; }
source /opt/ros/humble/setup.bash
source "$workspace/install/setup.bash"
echo "경로 $route · 글로벌 속도 상한 $speed m/s"
rviz=false
if [[ -n "${DISPLAY:-}" || -n "${WAYLAND_DISPLAY:-}" ]]; then rviz=true; fi
exec ros2 launch course_bringup race_launch.py profile:=premapped \
    course_file:="$course" route_speed:="$speed" require_joystick:=true \
    use_slam:=true use_rviz:="$rviz" planner_scan_range:=5.5 detour_lookahead:=5.0 \
    detour_corner_extension:=1.8 early_duct_handoff:=true reverse_extra_distance:=0.30
