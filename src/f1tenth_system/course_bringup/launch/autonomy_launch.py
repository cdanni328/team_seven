"""자율주행 노드만 실행 (하드웨어 드라이버 없음): 인지 + SLAM + 판단 + 제어. 구현명세서 9장.

race_launch.py가 bringup_launch.py(센서·VESC·조이스틱·mux)와 함께 이것을 포함한다.
하드웨어 없이 bag 재생이나 시뮬레이션으로 검증할 때는 이것만 띄운다.

  ros2 launch course_bringup autonomy_launch.py profile:=safe
  ros2 launch course_bringup autonomy_launch.py profile:=repeat use_sim_time:=true   # bag 재생 (--clock)
  ros2 launch course_bringup autonomy_launch.py use_slam:=false   # 차선 검출만 확인 (lane_check.rviz)

RViz(use_rviz, 기본 true)는 카메라 차선과 HSV 마스크 디버그 영상(/lane/debug_image)을 보여 준다.
race.rviz에서 감지한 좌우 차선과 지도에 누적된 차선은 노란색이다. use_slam:=true면 race.rviz(Fixed Frame map),
false면 lane_check.rviz(Fixed Frame base_link: 오도메트리·SLAM 없이 차체 기준으로 표시)를 쓴다.

프로파일(config/profiles/<profile>.yaml)은 노드 이름별 파라미터 덮어쓰기 파일이다.
각 노드의 parameters 목록 마지막에 넣으므로 패키지 기본 yaml보다 우선한다.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def cfg(pkg, name=None):
    return os.path.join(get_package_share_directory(pkg), 'config', (name or pkg) + '.yaml')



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
    profile = PathJoinSubstitution([share, 'config', 'profiles', [LaunchConfiguration('profile'), '.yaml']])
    sim = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    use_slam = IfCondition(LaunchConfiguration('use_slam'))
    rviz_dir = os.path.join(share, 'rviz')
    default_rviz = PythonExpression([
        "'", os.path.join(rviz_dir, 'race.rviz'), "' if '", LaunchConfiguration('use_slam'),
        "'.lower() == 'true' else '", os.path.join(rviz_dir, 'lane_check.rviz'), "'"])

    def node(pkg, exe, name, condition=None, extra=None):
        parameters = [cfg(pkg), sim, profile] + ([extra] if extra else [])
        speed_keys = {'lap_planner': ('v_cap', 1.0), 'duct_follower': ('max_speed', 0.375),
                      'mode_manager': ('duct_speed_limit', 0.375)}
        def launch_node(context):
            settings = list(parameters)
            speed = LaunchConfiguration('route_speed').perform(context)
            if speed and name in speed_keys:
                key, ratio = speed_keys[name]
                settings.append({key: float(speed) * ratio})
            return [Node(package=pkg, executable=exe, name=name, output='screen',
                         parameters=settings)]
        return OpaqueFunction(function=launch_node, condition=condition)

    joy_guard = {'require_joystick': ParameterValue(LaunchConfiguration('require_joystick'), value_type=bool)}

    joy_guard['reverse_extra_distance'] = ParameterValue(LaunchConfiguration('reverse_extra_distance'), value_type=float)

    return LaunchDescription([
        DeclareLaunchArgument('route_speed', default_value='', choices=['', '2', '2.5', '3', '3.5', '4'],
                              description='장애물 코스의 글로벌 속도 상한 [m/s]'),
        DeclareLaunchArgument('planner_scan_range', default_value='4.0'),
        DeclareLaunchArgument('early_duct_handoff', default_value='false'),
        DeclareLaunchArgument('detour_corner_extension', default_value='0.0'),
        DeclareLaunchArgument('detour_lookahead', default_value='3.5'),
        DeclareLaunchArgument('reverse_extra_distance', default_value='0.0'),
        DeclareLaunchArgument('course_file', default_value=os.path.join(workspace_maps_dir(), 'track.zip'),
                              description='mapping 저장 / premapped 로드 코스 파일'),
        DeclareLaunchArgument('profile', default_value='safe',
                              description='safe / repeat / fast / mapping / premapped'),
        DeclareLaunchArgument('use_slam', default_value='true',
                              description='false면 track_slam, lap_planner를 띄우지 않음'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='bag 재생(--clock)이면 true'),
        DeclareLaunchArgument('require_joystick', default_value='true',
                              description='true면 조이스틱 AUTONOMOUS일 때만 주행 (실차). 시뮬레이션만 false'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='RViz로 카메라 차선과 HSV 디버그 영상 표시'),
        DeclareLaunchArgument('rviz_config', default_value=default_rviz,
                              description='기본: use_slam true면 race.rviz, false면 lane_check.rviz'),
        # 인지
        node('lane_perception', 'lane_perception_node', 'lane_perception'),
        # 차선 가상 벽을 전 구간의 반응형 주행과 SLAM에 쓴다.
        node('lane_scan_fusion', 'lane_scan_fusion_node', 'lane_scan_fusion'),
        # 융합 스캔으로 통과 방향을 정하고, 원본 스캔으로 장애물 속도 상한을 계산한다.
        node('duct_follower', 'duct_follower_node', 'duct_follower'),
        node('mode_manager', 'mode_manager_node', 'mode_manager', extra=joy_guard),
        # SLAM + 판단
        GroupAction(condition=use_slam, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'slam_launch.py')),
                launch_arguments={'use_sim_time': LaunchConfiguration('use_sim_time'),
                                  'profile_file': profile}.items()),
            node('lap_planner', 'lap_planner_node', 'lap_planner', extra={
                'planner_scan_range': ParameterValue(LaunchConfiguration('planner_scan_range'), value_type=float),
                'early_duct_handoff': ParameterValue(LaunchConfiguration('early_duct_handoff'), value_type=bool),
                'detour_corner_extension': ParameterValue(LaunchConfiguration('detour_corner_extension'), value_type=float),
                'detour_lookahead': ParameterValue(LaunchConfiguration('detour_lookahead'), value_type=float),
                'course_file': ParameterValue(LaunchConfiguration('course_file'), value_type=str)}),
        ]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', LaunchConfiguration('rviz_config')], parameters=[sim],
             condition=IfCondition(LaunchConfiguration('use_rviz'))),
    ])
