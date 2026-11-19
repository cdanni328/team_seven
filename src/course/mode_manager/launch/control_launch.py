"""제어 3개 노드 실행: duct_follower(C++) + lane_follower + mode_manager.
차량 bringup(course_bringup bringup_launch.py)과 인지(lane_perception)는 따로 켠다.

  ros2 launch mode_manager control_launch.py
  ros2 launch mode_manager control_launch.py max_speed:=1.0   # 첫 실차 주행 (덕트·차선 최고속도 모두)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    def cfg(pkg):
        return os.path.join(get_package_share_directory(pkg), 'config', pkg + '.yaml')

    max_speed = ParameterValue(LaunchConfiguration('max_speed'), value_type=float)   # 1 이라고 써도 1.0으로
    return LaunchDescription([
        DeclareLaunchArgument('max_speed', default_value='1.0',
                              description='덕트·차선 최고속도 [m/s]. 시뮬 검증값은 덕트 4.0 / 차선 3.0'),
        Node(package='duct_follower', executable='duct_follower_node', name='duct_follower', output='screen',
             parameters=[cfg('duct_follower'), {'max_speed': max_speed}]),
        Node(package='lane_follower', executable='lane_follower_node', name='lane_follower', output='screen',
             parameters=[cfg('lane_follower'), {'v_max': max_speed}]),
        Node(package='mode_manager', executable='mode_manager_node', name='mode_manager', output='screen',
             parameters=[cfg('mode_manager')]),
    ])
