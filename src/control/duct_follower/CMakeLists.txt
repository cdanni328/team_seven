cmake_minimum_required(VERSION 3.8)
project(duct_follower)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# 판단 로직 (ROS 의존성 없음)
add_library(duct_logic src/duct_logic.cpp)
target_include_directories(duct_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_executable(duct_follower_node src/duct_follower_node.cpp)
target_link_libraries(duct_follower_node duct_logic)
ament_target_dependencies(duct_follower_node
  rclcpp sensor_msgs ackermann_msgs visualization_msgs geometry_msgs nav_msgs std_msgs)

install(TARGETS duct_logic duct_follower_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_duct_logic test/test_duct_logic.cpp)
  target_link_libraries(test_duct_logic duct_logic)
endif()

ament_package()
