cmake_minimum_required(VERSION 3.8)
project(course_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config rviz
  DESTINATION share/${PROJECT_NAME})

# 차량 보정 스크립트: ros2 run course_bringup straight_drive_test.py
install(PROGRAMS scripts/straight_drive_test.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
