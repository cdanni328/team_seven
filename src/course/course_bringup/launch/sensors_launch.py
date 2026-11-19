"""LiDAR + 카메라 + 센서 TF (+ RViz).

VESC 없이 센서 연결만 확인할 때 사용한다.

  ros2 launch course_bringup sensors_launch.py
  ros2 launch course_bringup sensors_launch.py use_lidar:=false          # 카메라만
  ros2 launch course_bringup sensors_launch.py video_device:=/dev/video2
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
    stack_share = get_package_share_directory('f1tenth_stack')

    args = [
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('use_camera', default_value='true'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument(
            'lidar_config',
            default_value=os.path.join(stack_share, 'config', 'sensors.yaml'),
            description='urg_node 파라미터 (IP, 각도 범위)'),
        DeclareLaunchArgument(
            'camera_config',
            default_value=os.path.join(share, 'config', 'camera.yaml'),
            description='usb_cam 파라미터'),
        DeclareLaunchArgument(
            'video_device', default_value='/dev/video0',
            description='카메라 장치 경로 (camera.yaml 값을 덮어씀)'),
        DeclareLaunchArgument(
            'rviz_config',
            default_value=os.path.join(share, 'rviz', 'sensors.rviz')),
    ]

    lidar = Node(
        package='urg_node',
        executable='urg_node_driver',
        name='urg_node',
        output='screen',
        parameters=[LaunchConfiguration('lidar_config')],
        condition=IfCondition(LaunchConfiguration('use_lidar')),
    )

    camera = Node(
        package='usb_cam',
        executable='usb_cam_node_exe',
        name='usb_cam',
        namespace='camera',
        output='screen',
        parameters=[
            LaunchConfiguration('camera_config'),
            {'video_device': LaunchConfiguration('video_device')},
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
