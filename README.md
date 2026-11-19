# team_seven

자동차공학실험 1/10 자율주행 차량 workspace (ROS 2 Humble, Jetson Orin Nano).
F1TENTH 대회용 `Miru_reference`에서 차량 구동에 필요한 부분만 가져왔다.
전체 계획은 [docs/자동차공학실험_계획서.md](docs/자동차공학실험_계획서.md) 참고.

## 구조

```
team_seven/
├── src/
│   ├── f1tenth_system/        # Miru_reference에서 복사: VESC driver, ackermann_mux, joy_teleop, f1tenth_stack
│   ├── common/f110_msgs/      # Miru_reference에서 복사: 공통 메시지
│   └── course/
│       └── course_bringup/    # 신규: 센서 + 구동 bringup, RViz 설정
│           ├── launch/sensors_launch.py   # LiDAR + 카메라 + TF (+ RViz)
│           ├── launch/bringup_launch.py   # sensors + VESC + 조이스틱 + mux
│           ├── config/camera.yaml         # usb_cam 파라미터
│           └── rviz/sensors.rviz          # LiDAR 점 + 카메라 영상
├── scripts/
│   ├── install_deps.sh        # Jetson 의존성 설치
│   └── udev/99-team-seven.rules
└── docs/
```

앞으로 추가할 패키지 (계획서 2.2절): `duct_follower`, `lane_perception`, `lane_follower`, `mode_manager`.

## Jetson 최초 설정

```bash
cd ~ && git clone <repo-url> team_seven && cd team_seven
./scripts/install_deps.sh          # 끝나면 재로그인 (video, dialout 그룹)
sudo cp scripts/udev/99-team-seven.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger

source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`--symlink-install`로 빌드하면 yaml·launch 수정이 재빌드 없이 반영된다.

## 1단계: 센서 연결 확인

### LiDAR (Hokuyo, Ethernet)
- LiDAR 기본 IP는 `192.168.0.10` (`src/f1tenth_system/f1tenth_stack/config/sensors.yaml`).
- Jetson 유선 포트에 같은 대역 고정 IP를 준다:
  ```bash
  nmcli con add type ethernet ifname eth0 con-name lidar ipv4.method manual ipv4.addresses 192.168.0.15/24
  nmcli con up lidar
  ping 192.168.0.10
  ```
  (`ip link`로 실제 인터페이스 이름 확인. Orin Nano devkit은 `eth0` 또는 `enP8p1s0`)

### 카메라 (USB)
```bash
v4l2-ctl --list-devices                         # 장치 번호 확인
v4l2-ctl -d /dev/video0 --list-formats-ext      # MJPG 640x480 지원 여부
ls -l /dev/v4l/by-id/                           # 번호가 바뀌지 않는 고정 경로
```
MJPG를 지원하지 않으면 `config/camera.yaml`의 `pixel_format`을 `yuyv2rgb`로 바꾼다.

> CSI 카메라(IMX219 등 리본 케이블)는 `usb_cam`으로 동작하지 않는다. 그 경우 `gscam`(GStreamer `nvarguscamerasrc`) 또는 NVIDIA Isaac ROS Argus 노드로 교체하고, 출력 topic을 `/camera/image_raw`로 맞춘다.

### 실행
```bash
ros2 launch course_bringup sensors_launch.py                    # LiDAR + 카메라 + RViz
ros2 launch course_bringup sensors_launch.py use_lidar:=false   # 카메라만
ros2 launch course_bringup sensors_launch.py video_device:=/dev/v4l/by-id/<...>
```

RViz(fixed frame `base_link`)에 LiDAR 점과 `Camera` 영상 패널이 보이면 성공이다.
Jetson에 모니터가 없으면 RViz는 노트북에서 띄운다 (같은 네트워크, 같은 `ROS_DOMAIN_ID`):
```bash
# Jetson
ros2 launch course_bringup sensors_launch.py use_rviz:=false
# 노트북
rviz2 -d src/course/course_bringup/rviz/sensors.rviz
```
Wi-Fi로 원본 영상을 보내면 느리므로, 노트북에서는 `ros2 run rqt_image_view rqt_image_view`에서 `/camera/image_raw/compressed`를 보는 것이 좋다.

### 점검 명령
```bash
ros2 topic hz /scan                  # Hokuyo UST-10LX 약 40 Hz
ros2 topic hz /camera/image_raw      # 약 30 Hz
ros2 run tf2_ros tf2_echo base_link laser
```

## 2단계: 차량 구동

```bash
ros2 launch course_bringup bringup_launch.py
```
VESC, 조이스틱, ackermann_mux가 함께 실행된다. 자율주행 노드는 `/drive`로 발행하고,
조이스틱(`/teleop`)이 항상 우선이다. 차량 보정값은 계획서 3장에 따라
`src/f1tenth_system/f1tenth_stack/config/vesc.yaml`에서 수정한다.

## 차량 실측 후 수정할 곳

| 항목 | 파일 |
| --- | --- |
| LiDAR·카메라 장착 위치 | `src/course/course_bringup/launch/sensors_launch.py` 상단 `LASER_TF`, `CAMERA_TF` |
| LiDAR IP, 각도 범위 | `src/f1tenth_system/f1tenth_stack/config/sensors.yaml` |
| 카메라 해상도, 포맷, 노출 | `src/course/course_bringup/config/camera.yaml` |
| 속도·조향 보정, 전류 제한, IMU | `src/f1tenth_system/f1tenth_stack/config/vesc.yaml` |
| 조이스틱 최대 속도·조향 | `src/f1tenth_system/f1tenth_stack/config/joy_teleop.yaml` |
