# team_seven

자동차공학실험 1/10 자율주행 차량 workspace (ROS 2 Humble, Jetson Orin Nano).
F1TENTH 대회용 `Miru_reference`에서 차량 구동에 필요한 부분만 가져왔다.
프로젝트 계획은 [docs/프로젝트_진행계획서.md](docs/프로젝트_진행계획서.md)(미션 공지 반영), 인지·판단 구현 명세는
[docs/구현명세서.md](docs/구현명세서.md), 차량 보정·패키지 상세는 [docs/자동차공학실험_계획서.md](docs/자동차공학실험_계획서.md) 참고.

## 2026-12-17 실차 주행 재실행 · LOR 2.5 m/s

방금 주행에 사용한 코스는 `maps/duct_position_routes/lor_2.5mps.zip`이다. 첫 코너 왼쪽과 두 번째 코너 오른쪽에 장애물을 놓고 직선 중간은 비워 둔 배치다. 2.5 m/s는 글로벌 경로의 속도 상한이다.

**이미 빌드한 Jetson**에서는 NoMachine 터미널에서 아래 블록만 실행한다. 기존 주행 창이 실행 중이면 조이스틱을 STOP에 두고 그 창에서 Ctrl+C로 먼저 종료한다.

```sh
cd ~/team_seven &&
export ROS_DOMAIN_ID=3 ROS_LOCALHOST_ONLY=0 &&
./scripts/lor 2.5
```

RViz의 차량 위치와 앞쪽 방향을 실차와 대조한다. 어긋나 있으면 STOP 상태에서 **2D Pose Estimate**로 위치와 방향을 지정한다. 라이다 스캔이 지도와 맞고 코스가 표시되면 조이스틱으로 AUTO를 선택한다. 주행을 마치면 조이스틱 STOP을 누르고 실행 터미널에서 Ctrl+C로 종료한다.

이 버전은 SQP 회피 경로가 거절되고 해당 장애물이 아직 앞에 있으면 Disparity에 주행을 넘긴다. 최초 지도 정합 후 odom으로 추종하는 동안에는 시간이나 누적 거리만으로 정지하지 않는다. 정합이 오래 끊기면 추정 위치와 실제 위치 사이의 오차가 커질 수 있다.

## Jetson 실차에서 last 코스로 주행하기

기존 ROS 2 Humble 차량 환경을 사용한다. 젯슨에 SSH로 접속한 Bash 터미널에서 실행한다. 저장소가 다른 경로에 있으면 첫 줄의 `~/team_seven`을 해당 경로로 바꾼다.

**1. 첫 실행 또는 원격 업데이트 후** 기존 주행 런치를 종료하고 아래 블록을 실행한다. 컴파일되는 Disparity 노드도 변경됐으므로 pull 후 빌드까지 필요하다. 단계가 실패하면 다음 명령은 실행되지 않는다.

```sh
cd ~/team_seven &&
git fetch origin &&
git switch last &&
git pull --ff-only origin last &&
source /opt/ros/humble/setup.bash &&
colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

**덕트 장애물 위치로 코스 선택** 업데이트와 빌드를 마친 뒤, 젯슨 SSH 터미널을 열 때 한 번 실행한다.

```sh
export PATH="$HOME/team_seven/scripts:$PATH"
```

NoMachine의 젯슨 터미널에서 조이스틱을 STOP에 두고 **모드와 속도**를 입력하면 RViz도 함께 열린다.

```sh
lor 2.5
```

세 글자는 주행 순서대로 **첫 번째 코너 · 직선 중간 · 두 번째 코너**의 장애물 위치다. 진행 방향에서 박스가 왼쪽이면 `l`, 오른쪽이면 `r`, 그 위치가 비었으면 `o`다. 예를 들어 `lor`는 첫 코너 왼쪽과 두 번째 코너 오른쪽, `lro`는 첫 코너 왼쪽과 직선 오른쪽, `oll`은 직선 왼쪽과 두 번째 코너 왼쪽에 박스가 있는 배치다.

| 비어 있는 위치 | 모드 |
|---|---|
| 첫 코너 | `oll`, `olr`, `orl`, `orr` |
| 직선 중간 | `lol`, `lor`, `rol`, `ror` |
| 두 번째 코너 | `llo`, `lro`, `rlo`, `rro` |

최종 지도에서 세 기준점은 각각 약 (−5.35, −1.47), (−2.28, −1.25), (1.04, 0.80) m로 잡았다. 공통 배치 가정은 28 × 20 cm 박스의 중심이 해당 위치의 기존 경로에서 좌우 24 cm 떨어지고 긴 변이 경로 진행 방향과 평행한 것이다.

속도는 `2`, `2.5`, `3`, `3.5`, `4` m/s 중 선택한다. 각 값은 글로벌 목표 속도의 상한이며 코너에서는 곡률·가감속 한계를 적용한다. 경로와 박스 위치는 [12개 배치 그림](maps/duct_position_routes/routes.png)과 [지도 좌표](maps/duct_position_routes/placements.yaml)에서 확인할 수 있다. 같은 명령을 전체 경로로 쓰면 `~/team_seven/scripts/drive_route.sh lor 2.5`다. 실행 후 아래 3번의 정합 확인을 거쳐 AUTONOMOUS를 선택한다. 기본 중앙 경로는 아래 2번으로 실행한다.

**2. 주행할 때마다** 차량을 매핑 때의 출발 위치와 진행 방향에 맞추고 조이스틱을 STOP에 둔 채 실행한다.

```sh
cd ~/team_seven &&
source /opt/ros/humble/setup.bash &&
source install/setup.bash &&
ros2 launch course_bringup race_launch.py \
  profile:=premapped use_slam:=true use_rviz:=false require_joystick:=true \
  course_file:="$PWD/maps/track_20261217_024028_clean_duct30_course_3mps.zip" \
  planner_scan_range:=5.5 detour_lookahead:=5.0 detour_corner_extension:=1.8 \
  early_duct_handoff:=true reverse_extra_distance:=0.30
```

12월 17일 검증 코스와 동일한 경로 좌표에 최고 3.0 m/s 속도 프로파일을 적용한다. SQP 회피 상한은 2.4 m/s(80%), Disparity 상한은 1.125 m/s다. 실제 장애물 위치는 차량 라이다가 관측한다. 다음 기록은 속도를 변경하기 전의 결과다. 비교에 사용한 박스 두 개 배치에서는 두 바퀴 동안 충돌이 없었다. 별도의 세 박스 시뮬레이션 세션에서는 7바퀴 시점에 누적 충돌 5회가 기록됐다.

**3. 출발 전 확인** 다른 Jetson SSH 터미널에서 아래 블록을 실행한다. 순서대로 조이스틱 보호와 조기 전환이 모두 `True`인지, 위치 정합이 `data: true`인지 확인한다. RViz에서 스캔과 지도가 맞는지 확인한 뒤 조이스틱으로 AUTONOMOUS를 선택한다. 주행을 멈출 때는 조이스틱 STOP을 누른다.

```sh
cd ~/team_seven &&
source /opt/ros/humble/setup.bash &&
source install/setup.bash &&
ros2 param get /mode_manager require_joystick &&
ros2 param get /lap_planner early_duct_handoff &&
ros2 topic echo /track_slam/localization_ok --once
```

## 12월 17일 검증 코스 시뮬레이션

ROS 2 Humble 워크스페이스를 빌드한 뒤 저장소 루트에서 실행한다.

```sh
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 OPENBLAS_NUM_THREADS=1
course="$PWD/maps/track_20261217_024028_clean_duct30"
ros2 launch course_sim sim_launch.py profile:=premapped world_start:=path \
  world_file:="${course}_sim_world.zip" course_file:="${course}_course_3mps.zip" \
  obstacles:="-5.65,-1.36,-62;-0.82,-0.63,23" use_rviz:=true wait_for_pose:=true
```

`rviz_world`의 **2D Pose Estimate**로 시작 위치와 진행 방향을 지정한다. 비교 주행의 출발 자세는 world 좌표 (0.57 m, 0.92 m), 방향 78°였다. 같은 조건에서 기존 정지 후 전환 동작을 비교하려면 실행 명령에 `early_duct_handoff:=false`를 추가한다.

## 수동 사전 매핑과 첫 바퀴부터 MAP 추종

차량 워크스페이스를 빌드하고 `install/setup.bash`(zsh에서는 `install/setup.zsh`)를 불러온 뒤 사용한다.

1. 출발선에 차량을 주행 방향으로 놓고 매핑을 실행한다.

   ```bash
   ros2 launch course_bringup race_launch.py profile:=mapping use_rviz:=true
   ```

2. 조이스틱 MANUAL로 트랙을 여러 바퀴 돈다(연속 매핑, slam_toolbox mapping과 같은 방식). 바퀴 수를 세지 않고 지도를 고정하지 않는다. 처음 왔던 곳으로 돌아오면 Karto 루프 닫기가 자세 그래프를 다시 최적화하고(`루프 닫힘 #N`), LiDAR 벽과 카메라 차선 레이어가 보정된 위치로 함께 갱신된다. 지도는 10초마다 `maps/track.map.zip`에 자동 저장된다(`지도 저장: … 루프 닫힘 N회`). 끝내기 전에 한 번 즉시 저장하고 매핑 실행을 종료한다.

   ```bash
   ros2 service call /track_slam/save_map std_srvs/srv/Trigger
   ```

   매핑이 끝나면 저장된 지도에서 양쪽 경계의 중앙을 따르는 경로를 생성한다(차량 없이 가능).

   ```bash
   ros2 run lap_planner build_course                     # maps/track.map.zip → maps/track.zip + track.png(미리보기)
   ros2 run lap_planner build_course --set v_cap=3.0     # 예: 목표 속도 상한을 바꿔서
   ```
3. 다음 실행에서는 차량을 매핑을 시작했던 위치와 방향에 놓는다.

   ```bash
   ros2 launch course_bringup race_launch.py profile:=premapped use_rviz:=true
   ```

   저장된 지도로 정합하고 RViz에 경로가 표시된다. AUTONOMOUS에서는 `/source=repeat`로 MAP 제어기를 사용한다. 지도에 없던 장애물이 경로와 겹치면 좌우 우회를 SLSQP로 계산한다. 지도 여유, 장애물과의 거리, 조향 한계를 통과한 경로를 추종하고 센터라인으로 복귀한다. 첫 MAP 출발 후 추종 명령이 해제되면 융합 스캔을 사용하는 disparity가 최고 1.125 m/s로 주행하고, MAP 조건이 회복되면 복귀한다. 전방 안전 속도 상한과 조이스틱 정지 조건이 주행에 우선한다. RViz의 차량 옆 **Current controller**에 MAP, Disparity, STOP과 속도 명령이 표시된다.

   위치 추정을 잃으면 RViz의 지도 화면에서 **2D Pose Estimate**를 선택한다. 지도에서 차량의 실제 위치를 클릭하고 차가 향하는 방향으로 드래그한다. `track_slam`이 이후 센서 관측 두 번에서 정합을 확인하면 MAP 추종이 다시 가능해진다. 시뮬레이션에서는 `rviz_vehicle` 창에서 위치 추정을 보정한다. `rviz_world`의 같은 도구는 시뮬레이터의 출발 자세를 지정한다.

   이미 저장된 ZIP은 생성 당시의 경로를 담고 있다. 기존 지도의 센터라인을 별도 파일로 만들어 시험할 수 있다.

   ```bash
   ros2 run lap_planner build_course --map maps/track.map.zip --out maps/sim.centerline.zip --free-start --set v_cap=1.5
   ros2 launch course_sim sim_launch.py profile:=premapped world_start:=path \
     world_file:="$PWD/maps/sim.centerline.zip" course_file:="$PWD/maps/sim.centerline.zip"
   ```

코스 파일 기본 위치는 워크스페이스의 `maps/`다(`course_file:=`로 바꿀 수 있다, 자세한 내용은 [maps/README.md](maps/README.md)). `track.zip`에는 `map.pgm`, `map.yaml`, 정합 레이어와 보정 궤적을 담은 `track-v1.cdr`, 출발점·폐합 여부를 담은 `meta.yaml`, 미터 단위 좌표와 m/s 단위 목표 속도를 담은 `waypoints.csv`가 들어 있다. `profile:=repeat`는 주행 중 첫 바퀴에서 학습하는 기존 방식이다. 시뮬레이터에서는 다음 두 명령을 순서대로 사용한다. 첫 실행에서는 같은 ROS 도메인과 `ROS_LOCALHOST_ONLY=1`인 조작 노드가 `/teleop`에 `AckermannDriveStamped`를 발행해야 차량이 움직인다. 시뮬레이션용 코스는 별도 파일에 저장한다.

```bash
ros2 launch course_sim sim_launch.py profile:=mapping          # maps/sim.zip
# 수동 한 바퀴와 저장 완료 후 첫 실행을 종료한다.
ros2 launch course_sim sim_launch.py profile:=premapped
```

### 실차 저장 지도로 시뮬레이션하기

워크스페이스 루트에서 실행한다. `world_file`은 시뮬레이터가 LiDAR와 차선 관측을 생성할 환경이고, `course_file`은 자율주행 스택이 정합·추종할 코스다. 실차 코스를 재현하려면 두 인자에 같은 ZIP을 지정한다.

```bash
ros2 launch course_sim sim_launch.py profile:=premapped \
  world_file:="$PWD/maps/track.zip" course_file:="$PWD/maps/track.zip" world_start:=path
```

`world_start:=path`는 첫 웨이포인트 위치와 경로 방향에서 시작한다. `world_start:=recorded`(기본값)는 매핑 첫 자세에서 출발 조건을 검사한다. RViz 없이 실행하려면 `use_rviz:=false`를 붙인다. 덕트와 장애물은 LiDAR 반사점이 뒷받침하는 점유 셀에서, 카메라 차선은 저장된 차선 좌표에서 모사한다. 시뮬레이션에서는 영상 검출과 바닥 마찰 오차를 재현하지 않는다.

#### 시뮬레이션에 박스 장애물 추가

`rviz_world`의 **Publish Point** 도구를 선택해 트랙 바닥을 클릭하면 주황색 박스가 놓인다. 클릭할 때마다 박스를 하나씩 추가할 수 있다. 출발 전에 배치하려면 실행 명령에 `wait_for_pose:=true`를 붙이고, 배치 후 같은 창의 **2D Pose Estimate**로 출발 위치와 방향을 지정한다.

박스는 대회 박스 실측값인 0.28 × 0.20 m(높이 0.30 m)이고, 기본으로 긴 변을 그 위치의 트랙 진행 방향에 맞춘다. 실행 시 `obstacle_length:=`, `obstacle_width:=`로 크기를 바꾸거나 `obstacles:='4.48,-0.83;3.0,-6.0,90'`처럼 여러 박스의 지도 XY 좌표[m]와 선택적으로 긴 변 방향[도]을 지정할 수 있다. 배치한 박스는 모의 LiDAR와 충돌 검사에 반영된다. 추가한 박스는 재실행하면 초기화되며, 실행 중에는 다음 명령으로 한꺼번에 제거할 수 있다.

```bash
ROS_LOCALHOST_ONLY=1 ros2 service call /sim/clear_obstacles std_srvs/srv/Trigger
```

## 차량 센서

| 센서 | 모델 | 연결 | 드라이버 | topic |
| --- | --- | --- | --- | --- |
| LiDAR | YDLIDAR TEA (360°, 20 Hz) | Ethernet, `192.168.0.11:8090` (TCP) | `ydlidar_ros2_driver` (src/third_party) | `/scan` |
| 카메라 | FLIR Blackfly S BFS-U3-23S3C (serial 25320914) | USB 3 | `spinnaker_camera_driver` (apt) | `/camera/image_raw` |

> Hokuyo(`urg_node`)나 USB 웹캠(`usb_cam`)용 설정이 아니다. Miru_reference의
> `f1tenth_stack/config/sensors.yaml`(Hokuyo)은 이 차량에서 쓰지 않는다.

## 구조

```
team_seven/
├── src/
│   ├── camera_perception/lane_perception/  # HSV·BEV 차선 인식과 보정 도구
│   ├── lidar_perception/lane_scan_fusion/  # LiDAR에 카메라 차선을 가상 벽으로 융합
│   ├── planning/lap_planner/               # 1바퀴 학습과 반복 주행
│   ├── control/
│   │   ├── duct_follower/                  # LiDAR와 카메라의 공통 추종기
│   │   ├── lane_follower/                  # 기존 카메라 제어기 단독 실행용
│   │   └── mode_manager/                   # 구간 판단, 명령 선택, /drive 발행
│   ├── f1tenth_system/
│   │   ├── course_bringup/                 # 센서·구동·자율주행 launch, 프로파일, RViz
│   │   ├── f1tenth_stack/
│   │   ├── vesc/
│   │   ├── ackermann_mux/
│   │   └── teleop_tools/
│   ├── course_sim/                         # 시뮬레이터와 트랙 RViz
│   ├── common/f110_msgs/                    # 공용 메시지
│   └── third_party/                        # YDLIDAR SDK와 ROS 드라이버
├── scripts/
│   ├── install_deps.sh        # Jetson 의존성 설치
│   └── udev/99-team-seven.rules
└── docs/
```

인지·판단 패키지 구현 상세는 [docs/구현명세서.md](docs/구현명세서.md), 제어는 [src/control/README.md](src/control/README.md).

## Jetson 최초 설정

```bash
cd ~ && git clone <repo-url> team_seven && cd team_seven
./scripts/install_deps.sh          # 끝나면 재로그인 (video, dialout 그룹)
sudo cp scripts/udev/99-team-seven.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger

source /opt/ros/humble/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

- `--symlink-install`로 빌드하면 yaml·launch 수정이 재빌드 없이 반영된다.
- YDLIDAR SDK는 `src/third_party/`에 있어 위 `colcon build` 한 번으로 SDK → 드라이버 순서로 빌드된다.
  공식 안내처럼 `sudo make install`로 `/usr/local`에 설치할 필요가 없다.
- `install_deps.sh`가 인지·판단 의존성을 설치한다. `track_slam`은 워크스페이스의 Karto 소스와 Ceres를 빌드한다.
  예전에 `install_deps.sh`를 이미 실행한 Jetson은 추가된 것만 설치하면 된다:
  ```bash
  sudo apt install -y ros-humble-slam-toolbox ros-humble-cv-bridge python3-scipy python3-opencv python3-pytest
  ```

## 1단계: 센서 연결 확인

### LiDAR (YDLIDAR TEA, Ethernet)
- 라이다 IP는 공장 기본값 `192.168.0.11`, TCP 포트 `8090` (`config/ydlidar.yaml`).
- Jetson 유선 포트(Orin Nano 이 차량은 **`eno1`**, `ip -br link`로 확인)에 같은 대역 고정 IP를 준다:
  ```bash
  nmcli con add type ethernet ifname eno1 con-name lidar ipv4.method manual \
    ipv4.addresses 192.168.0.15/24 ipv6.method disabled connection.autoconnect-priority 10
  nmcli con up lidar
  ping -c3 192.168.0.11
  ```
  - 이 Jetson에는 예전 프로필 `hokuyo-static`(`eno1`, `10.110.1.3/24`)도 있다. 지우지 않고
    `autoconnect-priority 10`으로 `lidar`가 먼저 붙게 했다. 링크가 올라왔는데 `10.110.1.3`이
    잡혀 있으면 `nmcli con up lidar`를 다시 실행한다.
  - `ip -br link show eno1`이 `NO-CARRIER`면 IP 문제가 아니라 케이블·라이다 전원 문제다.
  - ping이 안 되면 라이다 IP가 바뀐 것이다. 같은 대역을 훑어서 찾는다:
    ```bash
    for i in $(seq 1 254); do ping -c1 -W1 -I eno1 192.168.0.$i >/dev/null 2>&1 && echo "ALIVE 192.168.0.$i" & done; wait
    timeout 2 bash -c 'exec 3<>/dev/tcp/192.168.0.11/8090' && echo "8090 open"   # YDLIDAR 포트 확인
    ```

### 카메라 (FLIR Blackfly S, USB 3)
- UVC 웹캠이 아니므로 `/dev/video*`가 생기지 않는다. 연결 확인은 `lsusb`로 한다:
  ```bash
  lsusb | grep -i "Point Grey"       # 1e10:4000 Blackfly S BFS-U3-23S3C
  cat /sys/module/usbcore/parameters/usbfs_memory_mb   # 1000 이어야 함 (FLIR 권장 USB 버퍼)
  ```
- 다른 카메라로 바꾸면 `config/flir_camera.yaml`의 `serial_number`를 바꾼다. 라벨의 10진수
  serial을 쓰며, `lsusb -v`의 USB serial(16진수, 예: `01825DD2` = 25320914)과 같은 값이다.
- `pixel_format: 'BGR8'`(카메라 내부에서 debayer). 이 카메라는 `RGB8`을 받지 않고,
  기본값 `BayerRG8`은 RViz에서 흑백 모자이크로 보인다.
- 노출 값은 대소문자를 구분한다 (`'Off'`, `'Continuous'`). `'off'`는 무시된다.

### 실행
```bash
ros2 launch course_bringup sensors_launch.py                    # LiDAR + 카메라 + RViz
ros2 launch course_bringup sensors_launch.py use_lidar:=false   # 카메라만
ros2 launch course_bringup sensors_launch.py use_camera:=false  # LiDAR만
```

RViz(fixed frame `base_link`)에 LiDAR 점과 `Camera` 영상 패널이 보이면 성공이다.
Jetson에 모니터가 없으면 RViz는 노트북에서 띄운다 (같은 네트워크, 같은 `ROS_DOMAIN_ID`):
```bash
# Jetson
ros2 launch course_bringup sensors_launch.py use_rviz:=false
# 노트북
rviz2 -d src/f1tenth_system/course_bringup/rviz/sensors.rviz
```
원본 영상은 1280x720 컬러(약 83 MB/s)라 Wi-Fi로 보내면 느리다. 노트북에서는
`ros2 run rqt_image_view rqt_image_view`에서 `/camera/image_raw/compressed`를 보는 것이 좋다.

### 점검 명령
```bash
ros2 topic hz /scan                  # YDLIDAR TEA 약 20 Hz (한 바퀴 1515점)
ros2 topic hz /camera/camera_info    # 약 30 Hz (image_raw는 메시지가 커서 hz 측정이 느림)
ros2 run tf2_ros tf2_echo base_link laser
```

정상 로그와 무시해도 되는 메시지:
- LiDAR: `Lidar successfully connected [192.168.0.11:8090]`, `Model: TEA`, `health status good`
- LiDAR: 시작 직후 `Checksum error` 몇 줄, 이후 `Real points 1519 > fixed points 1515` 반복 → 무시 (한 바퀴 몇 점 버림)
- 카메라: `Unable to open camera calibration file [~/.ros/camera_info/camera.yaml]` → 캘리브레이션 전이라 정상

## 2단계: 차량 구동

```bash
ros2 launch course_bringup bringup_launch.py
```
VESC, 조이스틱, ackermann_mux가 함께 실행된다. 자율주행 노드는 `/drive`로 발행하고,
조이스틱(`/teleop`)이 항상 우선이다. 차량 보정값은 진행 계획서 4.2절 순서에 따라
`src/f1tenth_system/f1tenth_stack/config/vesc.yaml`에서 실측하며 고친다.

주의:
- `vesc.yaml`의 조향 gain/offset, `servo_min/max`, `speed_to_erpm_gain`은 아직 Miru 차량 값 그대로다.
  처음엔 바퀴를 띄운 상태에서 보정한다.
- 안전 시작값만 미리 낮춰 두었다: `current_max` 40 A, `speed_min/max` ±15000 ERPM(약 3.5 m/s),
  `joy_teleop.yaml` 조이스틱 최고 속도 0.8 m/s. 보정 후 속도를 올릴 때 함께 올린다.
- 직진 거리 테스트(`speed_to_erpm_gain` 보정, bringup 실행 중 다른 터미널에서, 조이스틱 deadman 대기):
  ```bash
  ros2 run course_bringup straight_drive_test.py --ros-args -p distance:=5.0 -p speed:=1.0
  ```
  `새 gain = 기존 gain × odom 거리 / 줄자 거리`, 3회 평균.
- `use_imu: true`. VESC가 `sensors/imu/raw`를 내지 않으면 `/odom`이 "Waiting for IMU message"에서
  멈추므로 `false`로 바꾼다.

### 수동 주행 영상 기록

Jetson에서 기존 차량 실행을 종료한 뒤 워크스페이스를 불러와 아래 명령을 실행한다. 녹화 실행의 mux는 조이스틱 명령만 받는다.

```bash
ros2 launch course_bringup manual_capture_launch.py
```

터미널에서 `/camera/image_raw`와 `/camera/meta` 구독 로그를 확인한 뒤 조이스틱을 **MANUAL**로 전환한다. 노란 차선이 보이는 밝은 구간과 어두운 구간을 한 번씩 지나고, 차량을 정지한 뒤 `Ctrl+C`로 기록을 마친다. 원본 영상은 30 fps 기준 약 83 MB/s다. 카메라에서 `/camera/image_raw/compressed`가 발행되는 환경에서는 용량을 줄이기 위해 `image_transport:=compressed`를 선택할 수 있다.

`~/rosbags/manual_camera_…/`에 카메라 설정과 `bag/`이 저장된다. `ros2 bag info <기록 폴더>/bag`에서 영상 토픽과 `/camera/meta`의 메시지 수가 모두 0보다 큰지 확인한다. 파라미터 조정에는 기록 폴더 전체를 사용한다.

## 3단계: 자율주행 (시연)

```bash
ros2 launch course_bringup race_launch.py profile:=safe      # 1차 시도: 반응형 안전 프로파일
ros2 launch course_bringup race_launch.py profile:=repeat    # 2차 시도: 첫 바퀴 학습 후 반복 주행
ros2 launch course_bringup race_launch.py profile:=fast      # repeat 검증이 안 됐을 때 2차 시도
```

- `bringup_launch.py`(센서·VESC·조이스틱·mux)와 `autonomy_launch.py`(인지·SLAM·경로 계획·공통 추종·명령 선택)를 함께 띄운다.
- `duct_follower`는 카메라 차선과 LiDAR 벽을 합친 `/scan_fused`에서 빈 공간을 골라 전 구간에서 Pure Pursuit로 추종한다.
  원본 `/scan`은 최종 속도의 장애물 감속·정지 상한에 쓴다.
- `track_slam`은 첫 바퀴 지도에 검증된 루프 폐합을 한 번 적용한 뒤, 고정 지도에서 위치를 추정한다.
- `repeat`는 확정 지도와 보정된 첫 바퀴 기록으로 전체 경로를 최적화한다. 두 번째 바퀴부터 추종 가능한 동안 카메라·덕트 양쪽에 그 경로를 쓰고, 추종 상태가 나빠지면 융합 벽을 따르는 반응형 주행으로 복귀한다.
  반복 추종의 예상 궤적과 현재 카메라가 관측한 차선 경계 사이의 여유가 부족해도 반응형 주행으로 복귀한다.
- 프로파일(`config/profiles/*.yaml`)은 노드별 속도·반복 주행 켜기만 덮어쓴다. 시연 현장에서는 코드가 아니라 `profile`만 바꾼다.
- 랩 수는 계속 집계한다. 실차는 세 바퀴를 마치면 운전자가 조이스틱의 STOP으로 정지한다.
- RViz는 `use_rviz:=true` 또는 노트북에서 `rviz2 -d install/course_bringup/share/course_bringup/rviz/race.rviz`로 연다.
  빨간 화살표는 현재 odom, 분홍색 선은 카메라 차선과 중심선, 연두색 점은 원본 LiDAR다.
- 확인 토픽은 `/mode`(DUCT/LANE), `/source`(기본 구성에서 duct/repeat/stop), `/lap_planner/state`, `/lap`이다.
- 실차 전에: 카메라 `bev_calibrator`·`hsv_tuner`(lane_perception), 차폭·휠베이스·최대 조향각을 각 노드 yaml에.
  경로 생성 기록은 `~/.ros/lap_planner/`에 남는다 (src/planning/lap_planner/README.md).

## 시뮬레이션 (노트북, 차량 없이)

```bash
ros2 launch course_sim sim_launch.py                  # repeat 프로파일, RViz 두 창
ros2 launch course_sim sim_launch.py profile:=safe box_seed:=7 odom_scale:=1.02 gyro_bias:=0.002
```

공지 트랙 모양에서 실제 자율주행 스택을 돌린다. `rviz_world` 창은 실제 트랙·차량·궤적(색 = 구간과 명령 출처),
`rviz_vehicle` 창은 실차 화면(SLAM 지도가 실시간으로 그려짐). `ROS_LOCALHOST_ONLY=1`을 강제하므로 차량에 명령이 가지 않는다.
자세한 내용은 [src/course_sim/README.md](src/course_sim/README.md).

## 차량 실측 후 수정할 곳

| 항목 | 파일 |
| --- | --- |
| LiDAR·카메라 장착 위치 | `src/f1tenth_system/course_bringup/launch/sensors_launch.py` 상단 `LASER_TF`, `CAMERA_TF` |
| LiDAR IP, 포트, 주기, 각도·거리 범위 | `src/f1tenth_system/course_bringup/config/ydlidar.yaml` |
| 카메라 serial, 해상도, 포맷, 노출, 캘리브레이션 | `src/f1tenth_system/course_bringup/config/flir_camera.yaml` |
| 속도·조향 보정, 전류 제한, IMU | `src/f1tenth_system/f1tenth_stack/config/vesc.yaml` |
| 조이스틱 최대 속도·조향 | `src/f1tenth_system/f1tenth_stack/config/joy_teleop.yaml` |
| 차선 폭, HSV 범위, ROI | `src/camera_perception/lane_perception/config/lane_perception.yaml` (`hsv_tuner`) |
| 카메라 BEV homography | `src/camera_perception/lane_perception/config/bev_homography.yaml` (`bev_calibrator`) |
| 차폭/2, 휠베이스, 최대 조향각, 반복 주행 속도 | `src/planning/lap_planner/config/lap_planner.yaml`, 공통 추종기와 모드 선택 yaml, `course_bringup/config/profiles/` |

## third_party 수정 내역

`ydlidar_ros2_driver`는 SDK가 `/usr/local`에 설치됐다고 가정해 워크스페이스 빌드 시
`cannot find -lydlidar_sdk`로 링크가 실패한다. 다음 두 곳을 고쳤다 (`team_seven:` 주석):
- `CMakeLists.txt`: `link_directories`에 `${ydlidar_sdk_DIR}/../..` (= `install/ydlidar_sdk/lib`) 추가
- `package.xml`: `<build_depend>ydlidar_sdk</build_depend>` 추가 (빌드 순서)

upstream을 다시 받으면 이 두 줄을 다시 넣어야 한다.
