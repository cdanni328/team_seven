"""자율주행 노드만 실행 (하드웨어 드라이버 없음): 인지 + SLAM + 판단 + 제어. 구현명세서 9장.

race_launch.py가 bringup_launch.py(센서·VESC·조이스틱·mux)와 함께 이것을 포함한다.
하드웨어 없이 bag 재생이나 시뮬레이션으로 검증할 때는 이것만 띄운다.

  ros2 launch course_bringup autonomy_launch.py profile:=safe
  ros2 launch course_bringup autonomy_launch.py profile:=repeat use_sim_time:=true   # bag 재생 (--clock)

프로파일(config/profiles/<profile>.yaml)은 노드 이름별 파라미터 덮어쓰기 파일이다.
각 노드의 parameters 목록 마지막에 넣으므로 패키지 기본 yaml보다 우선한다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def cfg(pkg, name=None):
    return os.path.join(get_package_share_directory(pkg), 'config', (name or pkg) + '.yaml')


def generate_launch_description():
    share = get_package_share_directory('course_bringup')
    profile = PathJoinSubstitution([share, 'config', 'profiles', [LaunchConfiguration('profile'), '.yaml']])
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    use_slam = IfCondition(LaunchConfiguration('use_slam'))

    def node(pkg, exe, name, condition=None):
        return Node(package=pkg, executable=exe, name=name, output='screen',
                    parameters=[cfg(pkg), sim, profile], condition=condition)

    return LaunchDescription([
        DeclareLaunchArgument('profile', default_value='safe',
                              description='safe(1차 시도) / repeat(2차 시도) / fast'),
        DeclareLaunchArgument('use_slam', default_value='true',
                              description='false면 slam_toolbox, lap_planner를 띄우지 않음'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='bag 재생(--clock)이면 true'),
        # 인지
        node('lane_perception', 'lane_perception_node', 'lane_perception'),
        # 차선 가상 벽은 SLAM 지도와 카메라·덕트 경계의 저속 연결에 쓴다.
        node('lane_scan_fusion', 'lane_scan_fusion_node', 'lane_scan_fusion'),
        # 원본 LiDAR 통로와 카메라 중심선을 같은 추종기에서 처리한다.
        node('duct_follower', 'duct_follower_node', 'duct_follower'),
        node('mode_manager', 'mode_manager_node', 'mode_manager'),
        # SLAM + 판단
        GroupAction(condition=use_slam, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'slam_launch.py')),
                launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time')}.items()),
            node('lap_planner', 'lap_planner_node', 'lap_planner'),
        ]),
    ])
