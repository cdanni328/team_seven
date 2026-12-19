# 자동차공학실험 · 7조정밀독주 1/10 자율주행 차량

**팀 이름** 7조정밀독주

**팀장** 최정환 · **팀원** 고선민, 나태우, 오태빈

Jetson Orin Nano와 ROS 2 Humble 기반의 자율주행 차량이다. LiDAR와 카메라 차선 관측으로 코스를 매핑하고, 저장된 지도에서 차량 위치를 추정해 글로벌 경로를 추종한다. 차량 구동에는 F1TENTH용 `Miru_reference`의 구성 요소를 사용했다.

## 제출 자료

| 자료 | 내용 |
|---|---|
| 최종 발표자료 · [PPTX](docs/presentation/2026_자동차공학실험-7조정밀독주.pptx) · [PDF](docs/presentation/2026_자동차공학실험-7조정밀독주.pdf) | 차량 설계, 인지·판단·제어 알고리즘과 실차 주행 결과 (47장) |
| [하드웨어 설계 및 도면](hardware/README.md) | 베이스 프레임, 카메라 마운트, 쇼크 프리로드 링의 CAD·가공·출력 파일과 부품·튜닝 계획 |
| [자율주행 소스](src/) · [구현 명세](docs/구현명세서.md) | 센서 인지, 위치추정, 경로 계획, 차량 제어 |
| [제출 코스](maps/last_1217_duct30_course_2p5mps.zip) | 12월 17일 실차에서 사용한 덕트 30 코스의 지도와 속도별 웨이포인트 |
| [운용 가이드](OPERATIONS.md) | Jetson 의존성 설치, 센서 설정, 매핑·지도 저장, 시뮬레이션 |
| [실험 계획서](docs/자동차공학실험_계획서.md) · [프로젝트 진행계획서](docs/프로젝트_진행계획서.md) | 차량 구성, 보정 항목, 프로젝트 계획 |

## 구현 알고리즘

1. **차선 인지와 지도 작성** — YOLO 분할 모델로 노란 차선의 경계를 추출해 LiDAR 스캔에 가상 벽으로 합친다. 수동 매핑 때는 Karto SLAM이 원본 LiDAR로 자세와 루프를 정합하고, 덕트 벽과 차선은 별도 레이어로 저장한다.
2. **위치 추정** — 사전 매핑 주행에서는 현재 센서 관측을 저장 지도의 대응 레이어에 정합한다. 정합을 잠시 잃으면 마지막 지도 보정과 VESC 오도메트리로 위치를 갱신한다. 제출 설정의 한도는 2.5초 또는 3.0m다.
3. **경로 계획과 장애물 회피** — 통로 여유를 제약으로 두고 SLSQP로 경로의 굽힘을 줄인다. 곡률과 가감속 한계로 지점별 목표 속도를 정한다. 주행 중 경로 앞에 새로운 물체가 나타나면 해당 구간의 우회 경로를 계산하고, 우회가 어려우면 Disparity 방식으로 통과 가능한 틈을 찾는다.
4. **경로 추종과 구동** — MAP 제어기가 속도에 따라 전방 목표점을 고르고 필요한 횡가속도를 조향각으로 변환한다. 모드 관리자가 MAP 또는 Disparity 명령을 선택하고, VESC가 속도와 조향 명령을 구동계에 전달한다.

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
