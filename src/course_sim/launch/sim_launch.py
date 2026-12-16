"""시뮬레이션: 자율주행 스택(autonomy_launch.py) + course_sim + RViz 두 개.

  ros2 launch course_sim sim_launch.py                      # 2차 시도와 같은 repeat 프로파일
  ros2 launch course_sim sim_launch.py profile:=safe        # 1차 시도 (반응형만)
  ros2 launch course_sim sim_launch.py box_seed:=7          # 박스를 LiDAR 구간에 무작위 배치
  ros2 launch course_sim sim_launch.py odom_scale:=1.02 gyro_bias:=0.002   # odom 오차
  ros2 launch course_sim sim_launch.py pipe_gap:=0.0        # 테이프 끝과 파이프를 딱 붙임 (기본 0.3 m 간격)
  ros2 launch course_sim sim_launch.py use_autonomy:=false  # 시뮬레이터 + RViz만 (주행은 다른 터미널에서 autonomy_launch.py)
  ros2 launch course_sim sim_launch.py wait_for_pose:=true  # rviz_world에서 초기 위치와 방향을 지정한 뒤 출발

RViz 창 1 (world.rviz): 실제 트랙·차량·궤적 (시뮬레이터만 아는 실제 위치)
RViz 창 2 (course_bringup race.rviz): 실차에서 보는 화면 — SLAM 지도, 스캔, 1바퀴 기록, 반복 경로

안전: ROS_LOCALHOST_ONLY=1을 강제한다. 같은 네트워크에 차량이 켜져 있어도 이 노트북의 /drive가 차로 가지 않는다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue



def workspace_maps_dir():
    """코스·지도 저장 폴더: <워크스페이스>/maps. 설치 경로 <ws>/install/course_bringup/share/course_bringup 에서
    네 단계 위가 워크스페이스다. 워크스페이스 구조가 아니면 ~/.ros/courses."""
    ws = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.realpath(get_package_share_directory('course_bringup'))))))
    if os.path.isdir(os.path.join(ws, 'src')):
        return os.path.join(ws, 'maps')
    return os.path.expanduser('~/.ros/courses')

def generate_launch_description():
    sim_share = get_package_share_directory('course_sim')
    bringup_share = get_package_share_directory('course_bringup')
    lc = LaunchConfiguration
    return LaunchDescription([
        SetEnvironmentVariable('ROS_LOCALHOST_ONLY', '1'),
        DeclareLaunchArgument('world_start', default_value='recorded', choices=['recorded', 'path'],
                              description='지도 트랙 출발 자세: 매핑 시작점(recorded) 또는 첫 웨이포인트(path)'),
        DeclareLaunchArgument('world_file', default_value='', description='시뮬레이션 트랙으로 쓸 premapped 코스 ZIP (기본: 타원 트랙)'),
        DeclareLaunchArgument('course_file', default_value=os.path.join(workspace_maps_dir(), 'sim.zip'),
                              description='mapping 저장 / premapped 로드 코스 파일'),
        DeclareLaunchArgument('profile', default_value='repeat', description='safe / repeat / fast / mapping / premapped'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('use_autonomy', default_value='true',
                              description='false면 자율주행 스택을 띄우지 않음 (다른 터미널에서 autonomy_launch.py)'),
        DeclareLaunchArgument('wait_for_pose', default_value='false',
                              description='true면 RViz 2D Pose Estimate로 초기 자세를 지정할 때까지 대기'),
        DeclareLaunchArgument('early_duct_handoff', default_value=PythonExpression(
            ["'true' if '", lc('profile'), "' == 'premapped' else 'false'"])),
        DeclareLaunchArgument('obstacles', default_value='',
                              description='시작할 때 추가할 박스 (x,y;x,y,각도 — m, 각도는 긴 변 방향 [도], 없으면 트랙 진행 방향)'),
        DeclareLaunchArgument('obstacle_length', default_value='0.28', description='추가 박스 긴 변 [m] (대회 박스 실측)'),
        DeclareLaunchArgument('obstacle_width', default_value='0.20', description='추가 박스 짧은 변 [m]'),
        DeclareLaunchArgument('obstacle_height', default_value='0.30', description='추가 박스 높이 [m] (표시용)'),
        DeclareLaunchArgument('pipe_gap', default_value='0.3',
                              description='노란 테이프 끝과 덕트 파이프 시작 사이 간격 [m]'),
        DeclareLaunchArgument('cam_start', default_value='-2.0',
                              description='카메라 구간 시작 s [m] (음수 = 출발선 뒤)'),
        DeclareLaunchArgument('cam_end', default_value='-1.0',
                              description='카메라 구간 끝 s [m] (음수 = 기본: 오른쪽 커브 35% 지점)'),
        DeclareLaunchArgument('box_seed', default_value='-1', description='-1 = 고정 배치, 0 이상 = 무작위'),
        DeclareLaunchArgument('odom_scale', default_value='1.0', description='odom 속도 배율 (오차)'),
        DeclareLaunchArgument('gyro_bias', default_value='0.0', description='odom 각속도 바이어스 [rad/s]'),
        # 시뮬레이터에는 조이스틱이 없으므로 안전장치를 끄고, RViz는 아래 두 개를 쓴다.
        # scoped: Humble은 include 인자가 바깥으로 새므로 use_rviz:=false가 아래 RViz까지 끄지 않게 감싼다.
        GroupAction(scoped=True, condition=IfCondition(lc('use_autonomy')), actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(bringup_share, 'launch', 'autonomy_launch.py')),
                launch_arguments={'profile': lc('profile'), 'course_file': lc('course_file'), 'require_joystick': 'false',
                                  'planner_scan_range': PythonExpression(["'5.5' if '", lc('profile'), "' == 'premapped' else '4.0'"]),
                                  'early_duct_handoff': lc('early_duct_handoff'),
                                  'detour_corner_extension': PythonExpression(["'1.8' if '", lc('profile'), "' == 'premapped' else '0.0'"]),
                                  'detour_lookahead': PythonExpression(["'5.0' if '", lc('profile'), "' == 'premapped' else '3.5'"]),
                                  'reverse_extra_distance': PythonExpression(["'0.30' if '", lc('profile'), "' == 'premapped' else '0.0'"]),
                                  'use_rviz': 'false'}.items()),
        ]),
        Node(package='course_sim', executable='course_sim_node', name='course_sim', output='screen',
             parameters=[{
                 'profile': lc('profile'),
                 'world_start': lc('world_start'),
                 'world_file': ParameterValue(lc('world_file'), value_type=str),
                 'wait_for_pose': ParameterValue(lc('wait_for_pose'), value_type=bool),
                 'obstacles': ParameterValue(lc('obstacles'), value_type=str),
                 'obstacle_length': ParameterValue(lc('obstacle_length'), value_type=float),
                 'obstacle_width': ParameterValue(lc('obstacle_width'), value_type=float),
                 'obstacle_height': ParameterValue(lc('obstacle_height'), value_type=float),
                 'pipe_gap': ParameterValue(lc('pipe_gap'), value_type=float),
                 'cam_start': ParameterValue(lc('cam_start'), value_type=float),
                 'cam_end': ParameterValue(lc('cam_end'), value_type=float),
                 'box_seed': ParameterValue(lc('box_seed'), value_type=int),
                 'odom_scale': ParameterValue(lc('odom_scale'), value_type=float),
                 'gyro_bias': ParameterValue(lc('gyro_bias'), value_type=float),
             }]),
        Node(package='rviz2', executable='rviz2', name='rviz_world', output='log',
             arguments=['-d', os.path.join(sim_share, 'rviz', 'world.rviz')],
             condition=IfCondition(lc('use_rviz'))),
        Node(package='rviz2', executable='rviz2', name='rviz_vehicle', output='log',
             arguments=['-d', os.path.join(bringup_share, 'rviz', 'race.rviz')],
             condition=IfCondition(lc('use_rviz'))),
    ])
