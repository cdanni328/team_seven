"""LiDAR + 카메라 + 센서 TF (+ RViz).

VESC 없이 센서 연결만 확인할 때 사용한다.

  ros2 launch course_bringup sensors_launch.py
  ros2 launch course_bringup sensors_launch.py use_lidar:=false          # 카메라만

카메라: FLIR Blackfly S (USB3 Vision) -> spinnaker_camera_driver, /camera/image_raw
LiDAR : YDLIDAR Ethernet (TCP 192.168.0.11:8090) -> ydlidar_ros2_driver, /scan
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# ---------- 차량 실측값으로 수정 ----------
# base_link = 후륜축 중심, x 전방 / y 왼쪽 / z 위 [m, rad]
# Miru_reference 차량값(0.297, 0, 0.11)으로 시작. 새 차량에서 줄자로 재서 바꾼다.
LASER_TF = {'x': '0.297', 'y': '0.0', 'z': '0.11',
            'roll': '0.0', 'pitch': '0.0', 'yaw': '0.0'}
# 카메라 몸체(camera_link: x 전방) 위치. pitch 양수 = 아래를 봄.
# 예시값이다. 장착 후 반드시 실측해서 바꾼다.
CAMERA_TF = {'x': '0.25', 'y': '0.0', 'z': '0.20',
             'roll': '0.0', 'pitch': '0.35', 'yaw': '0.0'}
# -------------------------------------------


def _static_tf(name, parent, child, tf):
    return Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name=name,
        arguments=[
            '--x', tf['x'], '--y', tf['y'], '--z', tf['z'],
            '--roll', tf['roll'], '--pitch', tf['pitch'], '--yaw', tf['yaw'],
            '--frame-id', parent, '--child-frame-id', child,
        ],
    )


def generate_launch_description():
    share = get_package_share_directory('course_bringup')

    args = [
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'lidar_config',
            default_value=os.path.join(share, 'config', 'ydlidar.yaml'),
            description='ydlidar_ros2_driver 파라미터 (IP, 포트, 각도 범위)'),
        DeclareLaunchArgument(
            'camera_config',
            default_value=os.path.join(share, 'config', 'flir_camera.yaml'),
            description='spinnaker_camera_driver 파라미터 (serial, 해상도, 노출)'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(share, 'rviz', 'sensors.rviz')),
    ]

    lidar = Node(
        package='ydlidar_ros2_driver',
        executable='ydlidar_ros2_driver_node',
        name='ydlidar',
        output='screen',
        parameters=[LaunchConfiguration('lidar_config')],
        condition=IfCondition(LaunchConfiguration('use_lidar')),
    )

    # Blackfly S 의 GenICam 노드 정의 파일 (driver 패키지에 포함)
    spinnaker_share = get_package_share_directory('spinnaker_camera_driver')
    camera = Node(
        package='spinnaker_camera_driver',
        executable='camera_driver_node',
        name='camera',
        output='screen',
        parameters=[
            LaunchConfiguration('camera_config'),
            {'parameter_file': os.path.join(spinnaker_share, 'config', 'blackfly_s.yaml')},
        ],
        condition=IfCondition(LaunchConfiguration('use_camera')),
    )

    laser_tf = _static_tf('static_baselink_to_laser', 'base_link', 'laser', LASER_TF)
    camera_tf = _static_tf('static_baselink_to_camera', 'base_link', 'camera_link', CAMERA_TF)
    # camera_link(x 전방) -> camera_optical_frame(z 전방, x 오른쪽, y 아래)
    optical_tf = _static_tf(
        'static_camera_to_optical', 'camera_link', 'camera_optical_frame',
        {'x': '0', 'y': '0', 'z': '0',
         'roll': '-1.5707963', 'pitch': '0', 'yaw': '-1.5707963'})

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', LaunchConfiguration('rviz_config')],
        condition=IfCondition(LaunchConfiguration('use_rviz')),
    )

    return LaunchDescription(args + [lidar, camera, laser_tf, camera_tf, optical_tf, rviz])
