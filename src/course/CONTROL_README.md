# 제어 파트 (duct_follower, lane_follower, mode_manager)

계획서 2.2절의 제어 패키지 3개. 시뮬레이터(f1tenth_gym, 공지 트랙을 흉내 낸 맵)에서 검증한 제어기(race_controller v1.5)를 팀 구조에 맞게 나눈 것이다.

## 데이터 흐름

```
/scan ──────────────┬──▶ duct_follower (C++) ──▶ /duct/drive ──┐
                    │                                           ├─▶ mode_manager ──▶ /drive ──▶ ackermann_mux
/lane/center_path ──┼──▶ lane_follower ──────▶ /lane/drive ────┤      (DUCT/LANE 판단,      (teleop이 항상 우선)
 (lane_perception)  │                   └────▶ /lane/ok ───────┘       하나만 선택)
                    └──────────────────────────────────────────────▶ (옆 벽 판단에 /scan 사용)
/drive ──▶ duct_follower, lane_follower (현재 속도 + 지연 보상용 명령 기록)
```

| 토픽 | 형식 | 보내는 노드 |
| --- | --- | --- |
| `/lane/center_path` | `nav_msgs/Path`, frame `base_link` (x 앞, y 왼쪽), 가까운 점부터 | lane_perception (인지) |
| `/duct/drive`, `/lane/drive` | `ackermann_msgs/AckermannDriveStamped` | 각 follower |
| `/lane/ok` | `std_msgs/Bool` (차선 점이 정상인지) | lane_follower |
| `/drive` | `AckermannDriveStamped` | **mode_manager만** |
| `/mode` | `std_msgs/String` (`DUCT` / `LANE`) | mode_manager |
| `/duct/target` | `visualization_msgs/Marker` (고른 빈 공간 방향) | duct_follower |

## 빌드와 실행

```bash
colcon build --symlink-install --packages-select duct_follower lane_follower mode_manager
source install/setup.bash
ros2 launch course_bringup bringup_launch.py          # 차량 (팀 bringup)
ros2 launch mode_manager control_launch.py            # 제어 3개, 최고속도 1.0 m/s
ros2 launch mode_manager control_launch.py max_speed:=2.0
colcon test --packages-select duct_follower && colcon test-result --verbose   # C++ 로직 테스트 7개
```

확인: `ros2 topic info /drive` → Publisher count 1, `ros2 topic echo /mode`.
실행 중 튜닝: `ros2 param set /duct_follower track_width 2.5`

## 판단 규칙 요약

- **duct_follower**: Disparity Extender로 빈 공간 가운데 점을 고르고 Pure Pursuit로 따라감. 속도는 √(a_lat × 반지름)과 정면 장애물 제동거리 중 작은 값. LiDAR를 0.1초 뒤 위치에서 본 모습으로 바꿔서 계산(지연 보상).
  원본 대비 개선 2가지: 빠진 빔을 옆 값으로 채움, 모서리는 평균 전 값으로 찾음.
- **lane_follower**: 중심선에서 0.5~2.0 m 점 7개를 뽑아 Pure Pursuit + 코너 감속. 엉뚱한 점(차 뒤, 3 m 초과, 0.5 m 넘게 튐)과 차 바로 앞 0.3 m 안 점은 버리고, 보이는 중심선이 1 m보다 짧으면(테이프 끝) 놓침으로 처리. 차선을 놓치면 0.5초간 마지막 정상 조향을 유지하며 감속 후 정지.
- **mode_manager**: 차선이 보이는 중이면 양옆이 끊김 없는 벽(옆 빔 90% 이상)일 때만 DUCT. 차선이 안 보이면 양옆 벽(30% 이상)이면 DUCT, 양옆이 비면 LANE. lane_follower가 놓침(False)을 보내면 바로 '안 보이는 중'으로 판단. LANE→DUCT는 0.3초, DUCT→LANE은 0.1초 유지돼야 전환(덕트 출구에서 차선을 넘지 않게), 출발 직후 1초 대기. 조향 변화 4 rad/s, 가감속 3 m/s² 제한. 구경꾼·화분을 덕트로 착각하지 않게 한 규칙이고, 랩을 도는 코스라 양방향 전환이다.

## 실측 후 바꿀 값

| 값 | 파일 | 측정 |
| --- | --- | --- |
| `wheelbase`, `max_steer` | 세 yaml 모두 | 줄자, 서보 보정(계획서 3.2) |
| `track_width`, `bubble` | duct_follower.yaml | 덕트 폭, 차폭/2 + 0.05~0.10 |
| `wall_dist` | mode_manager.yaml | 덕트 폭/2 + 0.4 정도 |
| `a_lat` | duct, lane yaml | 원 그리기에서 미끄러지는 속도 → v²/R |
| `predict_t` | duct, lane yaml | 조향 명령 → 바퀴 반응 시간 (슬로모션) |

## 검증 (시뮬레이터, 공지 트랙 가정 맵: 직선 8 m, 반지름 2.5 m, 파이프 폭 1.6 m)

- C++ `duct_logic`과 Python 검증본을 무작위 LiDAR 360개(잡음·빠진 빔 포함)로 비교: 차이 0
- 3노드 분리 버전 폐루프(간이 시뮬): 4바퀴 연속 완주, 10.1초 / 지연·잡음·서보 틀어짐 조건 9.9초 / 구경꾼 맵도 같음. 한 덩어리 버전과 1~2% 차이(노드 사이 한 주기 지연)
- 한 덩어리 버전의 f1tenth_gym 결과: 10/10 완주 10.35초, 구경꾼 + 카메라 끊김 5/5 완주 10.46초
- 덕트 출구·입구 수정(11/21): 카메라가 앞쪽 테이프만 보는 조건에서 출구 차선 이탈 0.34 m → 0.15 m, 테이프 넘은 시간 2.7초 → 0초. 수정 전에는 카메라 잡음 5 cm에서 덕트 입구 충돌, 수정 후 완주
- ROS 노드 부분은 이 작업 환경에 ROS가 없어 빌드 확인을 못 했다. 처음 빌드할 때 에러가 나면 메시지를 공유할 것
