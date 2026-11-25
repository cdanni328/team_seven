#!/usr/bin/env bash
# Jetson Orin Nano (JetPack 6 = Ubuntu 22.04, arm64) + ROS 2 Humble 기준 의존성 설치.
# ROS 2 Humble 자체(ros-humble-ros-base 이상)는 미리 설치되어 있어야 한다.
#   사용: cd ~/team_seven && ./scripts/install_deps.sh
set -euo pipefail
cd "$(dirname "$0")/.."

sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions python3-rosdep v4l-utils \
  ros-humble-spinnaker-camera-driver \
  ros-humble-image-transport-plugins \
  ros-humble-rqt-image-view \
  ros-humble-rviz2 \
  ros-humble-tf2-ros \
  ros-humble-joy \
  ros-humble-ackermann-msgs \
  ros-humble-serial-driver \
  ros-humble-asio-cmake-module \
  ros-humble-diagnostic-updater \
  ros-humble-slam-toolbox \
  ros-humble-cv-bridge \
  python3-scipy \
  python3-opencv \
  python3-pytest

# 나머지는 package.xml 기준으로 rosdep 이 채운다.
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y

# YDLIDAR SDK/드라이버는 src/third_party 에 있어 colcon build 로 같이 빌드된다 (apt 패키지 없음).

# 장치 접근 권한 (재로그인 후 적용)
sudo usermod -aG video,dialout "$USER"

echo
echo "완료. 재로그인 후 다음을 실행:"
echo "  source /opt/ros/humble/setup.bash && colcon build --symlink-install"
