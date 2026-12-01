"""첫 바퀴 지도 작성과 고정 지도 위치 추정. 구현명세서 7.1.

입력: /scan_fused, TF odom → base_link 및 base_link → laser, /lap
출력: /map, TF map → odom, /track_slam/reference, /track_slam/localization_ok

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
    share = get_package_share_directory('track_slam')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='bag 재생(--clock)이면 true'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(share, 'config', 'track_slam.yaml'),
                              description='track_slam 파라미터 파일'),
        DeclareLaunchArgument('profile_file', default_value=os.path.join(
            get_package_share_directory('course_bringup'), 'config', 'profiles', 'safe.yaml')),
        Node(package='track_slam', executable='track_slam_node', name='track_slam',
             output='screen',
             parameters=[LaunchConfiguration('slam_params_file'), LaunchConfiguration('profile_file'), {'use_sim_time': use_sim_time}]),
    ])
