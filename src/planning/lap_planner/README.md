# lap_planner — 1바퀴 학습 → 2·3바퀴 반복

구현명세서 7.2. 1바퀴는 반응형 주행(duct_follower + lane_follower)으로 달리며 지도와 경로를 모으고,
1바퀴 끝에 지도 통로 안에서 SLSQP로 최소 곡률 경로를 만든 뒤, 2·3바퀴 LiDAR 구간을 그 경로로 달린다.

## 상태

`WAIT_START → RECORD → BUILD → REPEAT(enable_repeat) / RECORD_ONLY / FAILED → DONE`

- 어느 상태에서든 차는 lap_planner 때문에 멈추지 않는다. REPEAT 외에는 `/repeat/active = false`.
- 3바퀴를 센 뒤 `done_extra_distance`(1.5 m)를 더 달리고 `/race/done = true` → mode_manager가 정지.
  (지도 좌표 출발선이 SLAM 오차만큼 실제와 어긋나도 결승선을 넘고 멈추게)

## 경로 생성 (1바퀴 끝, 별도 스레드)

1. 기준선: slam_toolbox 그래프 노드(`/slam_toolbox/graph_visualization`, 지도와 같은 보정된 위치)에서 1바퀴 구간.
   못 받으면 TF로 기록한 경로. (TF 기록은 loop closure 전 위치라 최종 지도와 어긋날 수 있다)
2. 출발점에서 자르고 이음매 섞기 → 0.2 m 재샘플 → 평활
3. 지도 통로: 법선 방향 폭 ∩ 여유 거리(distance transform) ≥ margin
4. SLSQP 최소 곡률 (목적 Σ‖p_{i+1}−2p_i+p_{i−1}‖² + w_dev Σd²)
5. 여유 거리 검증 → 곡률 기반 속도 프로파일

입력·결과는 `~/.ros/lap_planner/build_<시각>.npz`에 저장된다(`debug_dir`). 실차에서 실패해도 노트북에서 열어 본다:

```python
import numpy as np
d = np.load('build_20261217_101530.npz')
print(d['source'], d['error'])          # 기준선 출처(graph/tf), 실패 이유
d['map'], d['map_info']                  # 점유 격자, [해상도, 원점 x, 원점 y]
d['lap_tf'], d.get('lap_graph'), d.get('path'), d.get('speeds')
```

## 2·3바퀴 안전 복귀

하나라도 해당하면 반응형으로 (`/repeat/active = false`): TF 0.2 s 지연, 횡오차 0.3 m, 방향 35°, 위치 점프 0.3 m,
경로 앞 0.3~2.0 m에 지도에 없던 스캔 점 3개 이상(지도 벽·박스에서 0.1 m 안의 점은 제외).
다시 쓰려면 1 s 연속 정상 + 횡오차 < `reengage_lateral`.

## bag 재생으로 확인 (구현명세서 10.2)

차량에서 수동으로 1바퀴 이상 달리며 녹화:

```bash
ros2 bag record /scan /odom /tf /tf_static /camera/image_raw/compressed /drive /mode
```

노트북에서 재생 (자율주행 노드는 `/drive`를 내지만 차가 없으니 안전, 그래도 `ROS_LOCALHOST_ONLY=1` 권장):

```bash
export ROS_LOCALHOST_ONLY=1
ros2 launch course_bringup autonomy_launch.py profile:=safe use_sim_time:=true
ros2 bag play <bag> --clock
rviz2 -d install/course_bringup/share/course_bringup/rviz/race.rviz
```

- 카메라 bag이면 `lane_perception`이 `/camera/image_raw`를 받아야 한다. compressed만 녹화했으면
  `ros2 run image_transport republish compressed raw --ros-args -r in/compressed:=/camera/image_raw/compressed -r out:=/camera/image_raw`
- 확인할 것: `/lap_planner/state`가 RECORD → BUILD → RECORD_ONLY, 로그 '경로 생성 성공', RViz에서 지도 도넛이 닫히고
  반복 경로(파랑)가 통로 안에 있는지. 재생 중에는 bag의 `/drive`와 노드의 `/drive`가 섞이므로 주행 판단 확인용이 아니라
  지도·경로 생성 확인용이다.

## 실차 전에 바꿀 값

`config/lap_planner.yaml`: `car_half_width`(차폭/2), `wheelbase`, `max_steer`, `a_lat`, `v_cap`(프로파일),
`reengage_lateral`, `obstacle_known_tol`.
