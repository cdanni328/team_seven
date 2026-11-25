# team_seven

자동차공학실험 1/10 자율주행 차량 workspace (ROS 2 Humble, Jetson Orin Nano).
F1TENTH 대회용 `Miru_reference`에서 차량 구동에 필요한 부분만 가져왔다.
프로젝트 계획은 [docs/프로젝트_진행계획서.md](docs/프로젝트_진행계획서.md)(미션 공지 반영), 인지·판단 구현 명세는
[docs/구현명세서.md](docs/구현명세서.md), 차량 보정·패키지 상세는 [docs/자동차공학실험_계획서.md](docs/자동차공학실험_계획서.md) 참고.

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
│   ├── f1tenth_system/        # Miru_reference에서 복사: VESC driver, ackermann_mux, joy_teleop, f1tenth_stack
│   ├── common/f110_msgs/      # Miru_reference에서 복사: 공통 메시지
│   ├── third_party/           # YDLIDAR 공식 코드 (colcon으로 같이 빌드, sudo 설치 불필요)
│   │   ├── YDLidar-SDK/           # e008f32
│   │   └── ydlidar_ros2_driver/   # humble 브랜치 4ef70d3 + 워크스페이스 빌드용 수정 (아래 참고)
│   └── course/
│       └── course_bringup/    # 신규: 센서 + 구동 bringup, RViz 설정
│           ├── launch/sensors_launch.py   # LiDAR + 카메라 + TF (+ RViz)
│           ├── launch/bringup_launch.py   # sensors + VESC + 조이스틱 + mux
│           ├── config/ydlidar.yaml        # LiDAR IP·포트·주기
│           ├── config/flir_camera.yaml    # 카메라 serial·해상도·포맷·노출
│           └── rviz/sensors.rviz          # LiDAR 점 + 카메라 영상
├── scripts/
│   ├── install_deps.sh        # Jetson 의존성 설치
│   └── udev/99-team-seven.rules
└── docs/
```

앞으로 추가할 패키지 (진행 계획서 3.6절): `gap_follower`, `lane_detector`, `lane_follower`, `mode_manager`, `lap_memory`.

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
- 인지·판단 패키지용 의존성(`slam_toolbox`, `cv_bridge`, scipy, OpenCV, pytest)도 `install_deps.sh`에 들어 있다.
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
rviz2 -d src/course/course_bringup/rviz/sensors.rviz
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

## 차량 실측 후 수정할 곳

| 항목 | 파일 |
| --- | --- |
| LiDAR·카메라 장착 위치 | `src/course/course_bringup/launch/sensors_launch.py` 상단 `LASER_TF`, `CAMERA_TF` |
| LiDAR IP, 포트, 주기, 각도·거리 범위 | `src/course/course_bringup/config/ydlidar.yaml` |
| 카메라 serial, 해상도, 포맷, 노출, 캘리브레이션 | `src/course/course_bringup/config/flir_camera.yaml` |
| 속도·조향 보정, 전류 제한, IMU | `src/f1tenth_system/f1tenth_stack/config/vesc.yaml` |
| 조이스틱 최대 속도·조향 | `src/f1tenth_system/f1tenth_stack/config/joy_teleop.yaml` |

## third_party 수정 내역

`ydlidar_ros2_driver`는 SDK가 `/usr/local`에 설치됐다고 가정해 워크스페이스 빌드 시
`cannot find -lydlidar_sdk`로 링크가 실패한다. 다음 두 곳을 고쳤다 (`team_seven:` 주석):
- `CMakeLists.txt`: `link_directories`에 `${ydlidar_sdk_DIR}/../..` (= `install/ydlidar_sdk/lib`) 추가
- `package.xml`: `<build_depend>ydlidar_sdk</build_depend>` 추가 (빌드 순서)

upstream을 다시 받으면 이 두 줄을 다시 넣어야 한다.
