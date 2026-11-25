"""시연용 전체 실행: 차량 bringup(센서·VESC·조이스틱·mux) + 자율주행(autonomy_launch.py). 구현명세서 9장.

  ros2 launch course_bringup race_launch.py profile:=safe      # 1차 시도: 반응형 안전 프로파일
  ros2 launch course_bringup race_launch.py profile:=repeat    # 2차 시도: 1바퀴 학습 → 2·3바퀴 반복
  ros2 launch course_bringup race_launch.py profile:=fast      # 반응형 고속 (repeat 검증 실패 시 2차 시도)
  인자: use_slam:=false (SLAM·lap_planner 끔), use_rviz:=true (race.rviz)

시연 현장에서는 코드가 아니라 profile 인자만 바꾼다 (확정 결정 D9).
조이스틱(/teleop)은 언제나 자율주행(/drive)보다 우선이다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('course_bringup')
    launch_dir = os.path.join(share, 'launch')
    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='safe',
                              description='safe(1차 시도) / repeat(2차 시도) / fast'),
        DeclareLaunchArgument('use_slam', default_value='true',
                              description='false면 slam_toolbox, lap_planner를 띄우지 않음'),
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='true면 race.rviz (모니터 없는 Jetson이면 노트북에서 rviz2 -d 로)'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'bringup_launch.py')),
            launch_arguments={'use_rviz': 'false'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, 'autonomy_launch.py')),
            launch_arguments={'profile': LaunchConfiguration('profile'),
                              'use_slam': LaunchConfiguration('use_slam')}.items()),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'rviz', 'race.rviz')],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
