"""시연용 전체 실행: 차량 bringup(센서·VESC·조이스틱·mux) + 자율주행(autonomy_launch.py). 구현명세서 9장.

  ros2 launch course_bringup race_launch.py profile:=safe      # 1차 시도: 반응형 안전 프로파일
  ros2 launch course_bringup race_launch.py profile:=repeat    # 2차 시도: 첫 바퀴 학습 후 반복 주행
  ros2 launch course_bringup race_launch.py profile:=fast      # 반응형 고속 (repeat 검증 실패 시 2차 시도)
  인자: use_slam:=false (SLAM·lap_planner 끔), use_rviz:=true (race.rviz)

시연 현장에서는 코드가 아니라 profile 인자만 바꾼다 (확정 결정 D9).
조이스틱(/teleop)은 언제나 자율주행(/drive)보다 우선이다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration



def workspace_maps_dir():
    """코스·지도 저장 폴더: <워크스페이스>/maps. 설치 경로 <ws>/install/course_bringup/share/course_bringup 에서
    네 단계 위가 워크스페이스다. 워크스페이스 구조가 아니면 ~/.ros/courses."""
    ws = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.realpath(get_package_share_directory('course_bringup'))))))
    if os.path.isdir(os.path.join(ws, 'src')):
        return os.path.join(ws, 'maps')
    return os.path.expanduser('~/.ros/courses')

def generate_launch_description():
    share = get_package_share_directory('course_bringup')
    launch_dir = os.path.join(share, 'launch')
    return LaunchDescription([
        DeclareLaunchArgument('course_file', default_value=os.path.join(workspace_maps_dir(), 'track.zip'),
                              description='mapping 저장 / premapped 로드 코스 파일'),
        DeclareLaunchArgument('profile', default_value='safe',
                              description='safe / repeat / fast / mapping / premapped'),
        DeclareLaunchArgument('use_slam', default_value='true',
                              description='false면 track_slam, lap_planner를 띄우지 않음'),
        DeclareLaunchArgument('use_rviz', default_value='false',
                              description='true면 race.rviz (모니터 없는 Jetson이면 노트북에서 rviz2 -d 로)'),
        # Humble의 IncludeLaunchDescription은 launch_arguments를 바깥에도 그대로 남긴다.
        # 감싸지 않으면 bringup에 넘긴 use_rviz:=false가 사용자의 use_rviz:=true를 덮어써 RViz가 뜨지 않는다.
        GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'bringup_launch.py')),
                launch_arguments={'use_rviz': 'false'}.items()),
        ]),
        GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(launch_dir, 'autonomy_launch.py')),
                launch_arguments={'profile': LaunchConfiguration('profile'),
                                  'course_file': LaunchConfiguration('course_file'),
                                  'use_slam': LaunchConfiguration('use_slam'),
                                  'use_rviz': LaunchConfiguration('use_rviz')}.items()),
        ]),
    ])
