# lap_planner — 첫 바퀴 학습 후 반복 주행

구현명세서 7.2. 1바퀴는 융합 벽을 따르는 반응형 주행으로 지도와 경로를 모은다.
1바퀴가 끝나면 지도 통로 안에서 SLSQP로 전체 트랙의 최소 곡률 경로를 만든다.
`repeat` 프로파일은 두 번째 바퀴부터 추종 상태가 정상인 동안 카메라·덕트 구간 모두에서 그 경로를 선택한다.

## 상태

`WAIT_START → RECORD → BUILD → REPEAT(enable_repeat) / RECORD_ONLY / FAILED`

- `REPEAT`에서 추종 조건을 충족하면 `/repeat/active = true`다.
- `/lap`은 주행 중 계속 집계한다. 세 바퀴가 끝나면 실차 운전자가 조이스틱의 STOP으로 정지한다.

## 경로 생성 (1바퀴 끝, 별도 스레드)

1. 같은 시각의 확정 `/map`과 `/track_slam/reference`를 받고 보정된 첫 바퀴 구간을 기준선으로 사용한다. 대기 시간 안에 받지 못하면 반응형 주행을 유지한다.
2. 출발점에서 자르고 이음매 섞기 → 0.2 m 재샘플 → 평활
3. 지도 통로: 법선 방향 폭 ∩ 여유 거리(distance transform) ≥ margin
4. SLSQP 최소 곡률 (목적 Σ‖p_{i+1}−2p_i+p_{i−1}‖² + w_dev Σd²)
5. 주기 스플라인 평활화 → 여유 거리·조향 한계 검증 → 곡률 기반 속도 프로파일

입력·결과는 `~/.ros/lap_planner/build_<시각>.npz`에 저장된다(`debug_dir`). 실차에서 실패해도 노트북에서 열어 본다:

```python
import numpy as np
d = np.load('build_20261217_101530.npz')
print(d['source'], d['error'])          # 기준선 출처, 실패 이유
d['map'], d['map_info']                  # 점유 격자, [해상도, 원점 x, 원점 y]
d['lap_tf'], d.get('lap_graph'), d.get('path'), d.get('speeds')
```

## 반복 주행의 MAP 조향

전방 목표점으로부터 필요한 곡률을 구하고, 현재 odom 속도로 목표 횡가속도를 계산한다.
MAP 조향은 이 속도와 횡가속도로 룩업 테이블을 역조회해 조향각을 정한다.
`steering_lut_csv`가 비어 있으면 시뮬레이터와 같은 자전거 모델로 테이블을 생성한다.
실차 보정 CSV는 Miru 형식을 사용한다. 첫 행은 속도(m/s), 첫 열은 양의 조향각(rad),
나머지는 횡가속도(m/s²)다. 각 속도 열의 횡가속도는 0부터 증가하며 미측정 범위는 마지막 쪽에
`NaN`을 남길 수 있다. 테이블 속도 범위 밖에서는 기하학적 조향식을 적용한다.

## 반복 주행 중 반응형 복귀

하나라도 해당하면 반응형으로 (`/repeat/active = false`): 고정 지도 위치 추정 실패 또는 0.3 s 갱신 지연, TF 0.2 s 지연, 횡오차 0.3 m, 방향 35°, 위치 점프 0.3 m,
경로 앞 0.3~2.0 m에 지도에 없던 스캔 점 3개 이상(지도 벽·박스에서 0.1 m 안의 점은 제외).
카메라 차선과 예상 궤적 사이의 여유가 `car_half_width + safety_margin`보다 작거나, `LANE` 모드에서 비교 가능한 최신 경계가 없어도 복귀한다.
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
