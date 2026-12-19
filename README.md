# 자동차공학실험 · 7팀 1/10 자율주행 차량

Jetson Orin Nano와 ROS 2 Humble 기반의 자율주행 차량이다. LiDAR와 카메라 차선 관측으로 코스를 매핑하고, 저장된 지도에서 차량 위치를 추정해 글로벌 경로를 추종한다. 차량 구동에는 F1TENTH용 `Miru_reference`의 구성 요소를 사용했다.

## 제출 자료

| 자료 | 내용 |
|---|---|
| [7조 최종 발표자료](docs/presentation/자동차공학실험_7조_발표자료.pptx) | 자동차공학실험 최종 발표 슬라이드 (PowerPoint, 47장) |
| [하드웨어 설계 및 도면](hardware/README.md) | 베이스 프레임, 카메라 마운트, 쇼크 프리로드 링의 CAD·가공·출력 파일과 부품·튜닝 계획 |
| [자율주행 소스](src/) · [구현 명세](docs/구현명세서.md) | 센서 인지, 위치추정, 경로 계획, 차량 제어 |
| [제출 코스](maps/last_1217_duct30_course_2p5mps.zip) | 12월 17일 실차에서 사용한 덕트 30 코스의 지도와 속도별 웨이포인트 |
| [운용 가이드](OPERATIONS.md) | Jetson 의존성 설치, 센서 설정, 매핑·지도 저장, 시뮬레이션 |
| [실험 계획서](docs/자동차공학실험_계획서.md) · [프로젝트 진행계획서](docs/프로젝트_진행계획서.md) | 차량 구성, 보정 항목, 프로젝트 계획 |

## 실차 주행 재현

소프트웨어 기준은 12월 17일 실차 주행을 저장한 [last_checkpoint 커밋](https://github.com/cdanni328/team_seven/commit/9ac644e005d0a5175fd97cb052473dc42ba75095)이다. 제출 코스의 경로 속도 상한은 **2.5 m/s**, 웨이포인트 평균 목표 속도는 **2.26 m/s**다. 서보 오프셋 설정값은 **0.453**이다.

ROS 2 Humble, 센서 드라이버와 차량용 카메라 모델이 준비된 Jetson에서 새 Bash 터미널을 열고 최초 한 번 빌드한다. YOLO 차선 인식은 차량에 설치된 TensorRT 엔진 `~/lane_yolo/lane_v2_fp16.engine`을 사용한다.

```sh
git clone --branch main https://github.com/cdanni328/team_seven.git ~/team_seven_submission &&
cd ~/team_seven_submission &&
source /opt/ros/humble/setup.bash &&
colcon build --symlink-install --parallel-workers 2 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

차량을 매핑 때의 출발 위치·방향에 두고 조이스틱을 STOP으로 설정한다. NoMachine 터미널에서 다음 명령으로 주행 노드와 RViz를 실행한다.

```sh
cd ~/team_seven_submission &&
source /opt/ros/humble/setup.bash &&
source install/setup.bash &&
ros2 launch course_bringup race_launch.py \
  profile:=premapped use_slam:=true use_rviz:=true require_joystick:=true \
  course_file:="$PWD/maps/last_1217_duct30_course_2p5mps.zip"
```

같은 ROS 환경의 두 번째 터미널에서 상태를 확인한다.

```sh
cd ~/team_seven_submission &&
source /opt/ros/humble/setup.bash &&
source install/setup.bash &&
ros2 param get /mode_manager require_joystick &&
ros2 topic echo /track_slam/localization_ok --once
```

조이스틱 요구 설정이 `True`, 위치추정이 `data: true`이고 RViz에서 스캔과 지도가 겹치면 AUTONOMOUS를 선택한다. 초기 자세가 어긋나면 STOP 상태에서 **2D Pose Estimate**로 실제 위치와 앞방향을 지정한다. 주행 종료 시 조이스틱 STOP을 누른 뒤 실행 터미널에서 Ctrl+C를 누른다.
