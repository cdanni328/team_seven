"""차량 전체 bringup: 센서(LiDAR, 카메라, TF) + VESC + 조이스틱 + ackermann_mux.

f1tenth_stack/launch/bringup_launch.py 와 같은 구동 노드를 띄우되, LiDAR 와
센서 TF 는 sensors_launch.py 에서 한 번만 띄운다 (TF 중복 방지).

  ros2 launch course_bringup bringup_launch.py
  ros2 launch course_bringup bringup_launch.py use_rviz:=false

자율주행 노드는 /drive 로 발행한다. 조이스틱(/teleop, priority 100)이
/drive(priority 10)보다 우선이므로 조이스틱으로 언제든 끼어들 수 있다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('course_bringup')
    stack_cfg = os.path.join(get_package_share_directory('f1tenth_stack'), 'config')

    args = [
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('camera_config',
                              default_value=os.path.join(share, 'config', 'flir_camera.yaml')),
        # 차량 보정값(speed_to_erpm_gain, servo gain/offset 등)은 이 파일에서 수정한다.
        DeclareLaunchArgument('vesc_config',
                              default_value=os.path.join(stack_cfg, 'vesc.yaml')),
        DeclareLaunchArgument('joy_config',
                              default_value=os.path.join(stack_cfg, 'joy_teleop.yaml')),
        DeclareLaunchArgument('mux_config',
                              default_value=os.path.join(stack_cfg, 'mux.yaml')),
    ]

    sensors = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'sensors_launch.py')),
        launch_arguments={
            'use_lidar': LaunchConfiguration('use_lidar'),
            'use_camera': LaunchConfiguration('use_camera'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'camera_config': LaunchConfiguration('camera_config'),
        }.items(),
    )

    vesc_cfg = LaunchConfiguration('vesc_config')
    joy_cfg = LaunchConfiguration('joy_config')

    nodes = [
        Node(package='joy', executable='joy_node', name='joy',
             parameters=[joy_cfg]),
        Node(package='joy_teleop', executable='joy_teleop', name='joy_teleop',
             parameters=[joy_cfg]),
        Node(package='vesc_ackermann', executable='ackermann_to_vesc_node',
             name='ackermann_to_vesc_node', parameters=[vesc_cfg]),
        Node(package='vesc_ackermann', executable='vesc_to_odom_node',
             name='vesc_to_odom_node', parameters=[vesc_cfg]),
        Node(package='vesc_driver', executable='vesc_driver_node',
             name='vesc_driver_node', parameters=[vesc_cfg]),
        Node(package='ackermann_mux', executable='ackermann_mux', name='ackermann_mux',
             parameters=[LaunchConfiguration('mux_config')],
             remappings=[('ackermann_cmd_out', 'ackermann_drive')]),
    ]

    return LaunchDescription(args + [sensors] + nodes)
