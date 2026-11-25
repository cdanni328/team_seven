# 제어

`duct_follower`가 카메라 중심선과 원본 LiDAR의 통과 방향을 공통 Pure Pursuit로 추종한다.
`mode_manager`는 구간과 반복 주행 상태에 따라 명령을 고른다.
`lane_follower` 패키지는 기존 카메라 제어기의 단독 실행용이다.

## 데이터 흐름

```text
/scan, /scan_fused, /lane/{center,left,right}_path ─▶ duct_follower
duct_follower ─▶ /duct/drive, /lane/drive, /lane/ok, /control/speed_limit ─▶ mode_manager
/scan, /repeat/drive, /repeat/active, /race/done ─────────────────────────▶ mode_manager
mode_manager ─▶ /drive ─▶ ackermann_mux
```

| 토픽 | 형식 | 보내는 노드 |
| --- | --- | --- |
| `/lane/center_path` | `nav_msgs/Path`, frame `base_link` (x 앞, y 왼쪽), 가까운 점부터 | lane_perception (인지) |
| `/duct/drive`, `/lane/drive` | `ackermann_msgs/AckermannDriveStamped` | duct_follower |
| `/lane/ok` | `std_msgs/Bool` (추종에 필요한 길이의 중심선이 있는지) | duct_follower |
| `/control/speed_limit` | `std_msgs/Float32` (원본 LiDAR 기반 속도 상한) | duct_follower |
| `/drive` | `AckermannDriveStamped` | **mode_manager만** |
| `/mode` | `std_msgs/String` (`DUCT` / `LANE`) | mode_manager |
| `/duct/target` | `visualization_msgs/Marker` (고른 빈 공간 방향) | duct_follower |

## 빌드와 실행

```bash
colcon build --symlink-install --packages-select duct_follower mode_manager
source install/setup.bash
ros2 launch course_bringup bringup_launch.py          # 차량 (팀 bringup)
ros2 launch mode_manager control_launch.py            # 공통 추종기와 명령 선택기
ros2 launch mode_manager control_launch.py max_speed:=2.0
colcon test --packages-select duct_follower && colcon test-result --verbose
```

확인: `ros2 topic info /drive` → Publisher count 1, `ros2 topic echo /mode`.
실행 중 튜닝: `ros2 param set /duct_follower track_width 2.5`

## 주행 규칙

- 덕트에서는 원본 LiDAR 스캔을 지연 보상하고, Disparity Extender로 고른 빈 공간의 목표점을 추종한다.
- 카메라 구간에서는 중심선의 목표점을 추종한다. 관측된 차선 경계에 조향 궤적이 너무 가까우면 정지한다.
  중심선이 짧아지면 융합 스캔에서 앞쪽 양옆 통로를 확인한 동안에만 저속으로 연결한다.
- 명령 선택에는 원본 LiDAR의 양옆 벽과 `/lane/ok`를 사용한다. DUCT에서 반복 경로를 허용하며, 모든 명령에 원본 LiDAR 기반 속도 상한을 적용한다.

## 실측 후 바꿀 값

| 값 | 파일 | 측정 |
| --- | --- | --- |
| `wheelbase`, `max_steer` | duct_follower.yaml, mode_manager.yaml | 줄자, 서보 보정(계획서 3.2) |
| `track_width`, `bubble` | duct_follower.yaml | 덕트 폭, 차폭/2 + 0.05~0.10 |
| `wall_dist` | mode_manager.yaml | 덕트 폭/2 + 0.4 정도 |
| `a_lat` | duct_follower.yaml | 원 그리기에서 미끄러지는 속도 → v²/R |
| `predict_t` | duct_follower.yaml | 조향 명령 → 바퀴 반응 시간 (슬로모션) |

## 통합 전 제어 검증 기록

- C++ `duct_logic`과 Python 검증본을 무작위 LiDAR 360개(잡음·빠진 빔 포함)로 비교: 차이 0
- 3노드 분리 버전 폐루프(간이 시뮬): 4바퀴 연속 완주, 10.1초 / 지연·잡음·서보 틀어짐 조건 9.9초 / 구경꾼 맵도 같음. 한 덩어리 버전과 1~2% 차이(노드 사이 한 주기 지연)
- 한 덩어리 버전의 f1tenth_gym 결과: 10/10 완주 10.35초, 구경꾼 + 카메라 끊김 5/5 완주 10.46초
- 덕트 출구·입구 수정(11/21): 카메라가 앞쪽 테이프만 보는 조건에서 출구 차선 이탈 0.34 m → 0.15 m, 테이프 넘은 시간 2.7초 → 0초. 수정 전에는 카메라 잡음 5 cm에서 덕트 입구 충돌, 수정 후 완주
