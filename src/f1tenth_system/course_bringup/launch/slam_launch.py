"""slam_toolbox (online async, mapping 모드). 구현명세서 7.1.

입력: /scan_fused (lane_scan_fusion), TF odom → base_link (vesc_to_odom), base_link → laser (sensors_launch)
출력: /map, TF map → odom

  ros2 launch course_bringup slam_launch.py
  ros2 launch course_bringup slam_launch.py use_sim_time:=true     # bag 재생 (ros2 bag play --clock)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('course_bringup')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='bag 재생(--clock)이면 true'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(share, 'config', 'slam_toolbox.yaml'),
                              description='slam_toolbox 파라미터 파일'),
        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             output='screen',
             parameters=[LaunchConfiguration('slam_params_file'), {'use_sim_time': use_sim_time}]),
    ])
