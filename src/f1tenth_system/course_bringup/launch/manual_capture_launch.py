"""Record camera observations and odometry during joystick-only driving."""
from datetime import datetime
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def record_camera(context):
    camera_config = Path(LaunchConfiguration('camera_config').perform(context)).expanduser()
    settings = camera_config.read_bytes()
    root = Path(LaunchConfiguration('capture_root').perform(context)).expanduser()
    name = datetime.now().strftime('manual_camera_%Y%m%d_%H%M%S_%f')
    session = (root / name).resolve()
    session.mkdir(parents=True)
    (session / 'flir_camera.yaml').write_bytes(settings)

    transport = LaunchConfiguration('image_transport').perform(context)
    image = '/camera/image_raw/compressed' if transport == 'compressed' else '/camera/image_raw'
    return [
        LogInfo(msg=f'카메라 주행 기록 {session} | {image}'),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '--output', str(session / 'bag'), image,
                 '/camera/meta', '/camera/camera_info', '/camera/image_raw/camera_info',
                 '/odom', '/joy_teleop/mode'],
            output='screen',
        ),
    ]


def generate_launch_description():
    share = Path(get_package_share_directory('course_bringup'))
    return LaunchDescription([
        DeclareLaunchArgument('capture_root', default_value='~/rosbags',
                              description='시간별 카메라 기록 폴더를 만들 상위 폴더'),
        DeclareLaunchArgument('image_transport', default_value='raw', choices=['raw', 'compressed'],
                              description='raw는 원본 영상, compressed는 JPEG 토픽 발행 시 사용'),
        DeclareLaunchArgument('camera_config', default_value=str(share / 'config' / 'flir_camera.yaml'),
                              description='카메라 설정 YAML'),
        OpaqueFunction(function=record_camera),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch' / 'bringup_launch.py')),
            launch_arguments={
                'use_camera': 'true',
                'use_lidar': 'false',
                'use_rviz': 'false',
                'camera_config': LaunchConfiguration('camera_config'),
                'mux_config': str(share / 'config' / 'manual_capture_mux.yaml'),
            }.items(),
        ),
    ])
