cmake_minimum_required(VERSION 3.16)
project(track_slam)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization thread)
find_package(TBB REQUIRED)
find_package(Ceres QUIET)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/FrozenCourse.msg"
  "msg/LocalizationTiming.msg" "msg/PlannerTiming.msg" DEPENDENCIES nav_msgs std_msgs builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)

# Ceres가 없으면 SLAM 노드만 빼고 패키지(설정 파일)는 설치해, 워크스페이스 전체 colcon build가 멈추지 않게 한다.
# SLAM을 쓰려면: sudo apt install -y libceres-dev ros-humble-slam-toolbox  (또는 scripts/install_deps.sh) 후 다시 빌드.
if(NOT Ceres_FOUND)
  message(WARNING
    "track_slam: Ceres를 찾지 못해 track_slam_node를 빌드하지 않습니다 (use_slam:=true는 실행 불가). "
    "sudo apt install -y libceres-dev ros-humble-slam-toolbox 후 다시 빌드하세요.")
  install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
  ament_package()
  return()
endif()

add_library(track_karto SHARED
  vendor/karto_sdk/src/Karto.cpp
  vendor/karto_sdk/src/Mapper.cpp)
target_include_directories(track_karto SYSTEM PUBLIC vendor/karto_sdk/include)
ament_target_dependencies(track_karto rclcpp)
target_link_libraries(track_karto Eigen3::Eigen Boost::serialization Boost::thread TBB::tbb)
target_compile_options(track_karto PRIVATE -O2)

add_executable(track_slam_node src/track_slam_node.cpp src/pose_graph.cpp src/localization.cpp)
set_source_files_properties(src/localization.cpp PROPERTIES COMPILE_OPTIONS "-O2")
ament_target_dependencies(track_slam_node
  rclcpp sensor_msgs nav_msgs message_filters geometry_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs)
rosidl_get_typesupport_target(course_typesupport ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(track_slam_node track_karto Ceres::ceres ${course_typesupport})
target_compile_options(track_slam_node PRIVATE -Wall -Wextra -Wpedantic)
set_target_properties(track_slam_node PROPERTIES INSTALL_RPATH "$ORIGIN/..")

install(TARGETS track_karto LIBRARY DESTINATION lib)
install(TARGETS track_slam_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY vendor/karto_sdk/ DESTINATION share/${PROJECT_NAME}/karto_sdk
  FILES_MATCHING PATTERN "LICENSE*" PATTERN "COPYING*" PATTERN "README.md")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_localization test/test_localization.cpp src/localization.cpp)
  target_include_directories(test_localization PRIVATE src)
  target_link_libraries(test_localization track_karto)
endif()
ament_package()
