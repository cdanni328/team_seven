# maps

수동 매핑 결과(`profile:=mapping`)와 주행 코스가 저장되는 폴더. `race_launch.py`/`autonomy_launch.py`의
`course_file` 기본값이 `maps/track.zip`이다 (시뮬레이터는 `maps/sim.zip`).

| 파일 | 만드는 것 | 내용 |
| --- | --- | --- |
| `track.map.zip` | 매핑 중 10초마다 자동, 또는 `ros2 service call /track_slam/save_map std_srvs/srv/Trigger` | 지도, 센서별 정합점, 전체 주행 궤적, `meta.yaml`(출발점, 루프 닫힘 횟수, 키프레임 수) |
| `track.map.png` | 지도 파일을 저장할 때마다 같이 | 지도 미리보기 (검정 벽, 노랑 카메라 차선, 하늘색 주행 궤적, 초록 출발점) |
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

## 지도 보정 (scripts/maps/fill_lane_gaps.py)

카메라가 차선을 못 본 구간의 끊긴 경계를 주행 궤적을 따라 잇고, 필요하면 차가 지나간 자리의 허상 벽을 지운다.

```bash
python3 scripts/maps/fill_lane_gaps.py --dry-run                         # 찾은 구간만 확인 (track.map.fill.png)
python3 scripts/maps/fill_lane_gaps.py --map maps/track.map.raw.zip --out maps/track.map.zip --clear-driven 0.15
ros2 run lap_planner build_course --free-start --set v_cap=1.5           # 벽에 붙어 출발한 매핑이면 --free-start
```

## 저장소에 올린 지도 (2026-12-01 실차 매핑, 시계 방향, 23.6 m/바퀴)

| 파일 | 내용 |
| --- | --- |
| `track.map.raw.zip` | 매핑 원본 (키프레임 205, 루프 닫힘 1회). 카메라 구간 차선 끊김, 출발점 옆 허상 벽, 덕트 벽 겹침 있음 |
| `track.map.zip` | 보정본: 지나간 자리 0.15 m 허상 제거(벽 셀 197, LiDAR 점 4219) + 끊긴 차선 4구간 잇기 |
| `track.zip` | `build_course --free-start --set v_cap=1.5` 코스 (1.5 m/s, 최소 여유 0.234 m) |
| `track.map.png`, `track.map.fill.png`, `track.png` | 보정 지도, 이은 위치(자홍), 경로 미리보기 |

출발 위치: 매핑을 시작한 곳(위쪽 벽 옆, 경로보다 약 0.2 m 바깥). `sim.*`(시뮬레이터 시험)는 올리지 않는다.

## track_1202 (2026-12-02, safe + use_slam:=true 1바퀴, 24.5 m/바퀴)

`profile:=safe use_slam:=true`로 1바퀴 돈 뒤 track_slam이 확정한 지도를 `scripts/maps/save_live_map.py`로 저장했다
(센서별 레이어는 지도 셀로 근사). 덕트 벽이 한 줄이고 차선 가운데서 출발해 `--free-start`가 필요 없다.

| 파일 | 내용 |
| --- | --- |
| `track_1202.map.raw.zip` | 저장 원본 (기준 경로 98점, LiDAR 1996점, 차선 667점) |
| `track_1202.map.zip` | 보정본: 지나간 자리 0.15 m (모서리에서 궤적 위로 뻗은 차선 끝 벽 셀 8개 제거) + 안쪽 차선 틈 2곳 잇기 |
| `track_1202.zip` | `build_course --set v_cap=1.5` 코스 (SLSQP, 1.5 m/s, 최소 여유 0.232 m) |

이 코스로 premapped 첫 실차 시험은 실패했다 (원인 분석 전).
