# maps

수동 매핑 결과(`profile:=mapping`)와 주행 코스가 저장되는 폴더. `race_launch.py`/`autonomy_launch.py`의
`course_file` 기본값이 `maps/track.zip`이다 (시뮬레이터는 `maps/sim.zip`).

| 파일 | 만드는 것 | 내용 |
| --- | --- | --- |
| `track.map.zip` | 매핑 중 10초마다 자동, 또는 `ros2 service call /track_slam/save_map std_srvs/srv/Trigger` | 지도, 센서별 정합점, 전체 주행 궤적, `meta.yaml`(출발점, 루프 닫힘 횟수, 키프레임 수) |
| `track.zip` | `build_course` (매핑이 끝난 뒤) | 지도 파일 내용 + `waypoints.csv`(x, y [m], 목표 속도 [m/s]) |
| `track.png` | `build_course` | 지도 위 경로 미리보기 (파랑 느림 → 빨강 빠름, 초록 = 출발점) |

매핑(`profile:=mapping`)은 연속 매핑이다. 여러 바퀴를 돌며 루프 닫기로 지도를 계속 보정하고, 경로는 자동으로 만들지 않는다. `meta.yaml`의 `loop_closures`가 0이면 루프가 한 번도 닫히지 않은 지도다.

```bash
# 저장된 지도로 경로만 다시 만들기 (차량 없이 가능)
ros2 run lap_planner build_course                        # maps/track.map.zip → maps/track.zip
ros2 run lap_planner build_course --set v_cap=3.0        # 파라미터를 바꿔 다시 만들기
ros2 run lap_planner build_course --map maps/track.map.zip --out maps/track_slow.zip --set v_cap=1.5
# 저장된 코스로 주행
ros2 launch course_bringup race_launch.py profile:=premapped use_rviz:=true
ros2 launch course_bringup race_launch.py profile:=premapped course_file:=$HOME/team_seven/maps/track_slow.zip
```
