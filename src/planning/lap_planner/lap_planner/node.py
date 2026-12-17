"""lap_planner: 1바퀴 학습 → 이후 반복 주행 (구현명세서 7.2)

입력: TF map → base_link, /odom (속도), /drive (조향, 지연 보상용), /mode, /map, /scan (장애물 감시)
      /track_slam/reference (확정 지도에서 보정한 기록 경로), /track_slam/localization_ok
      /lane/left_path, /lane/right_path (현재 카메라 경계)
출력: /lap_planner/path, /lap_planner/recorded_path, /lap_planner/state, /lap,
      /repeat/drive, /repeat/active
mode_manager가 최종 /drive를 발행한다.
"""
from collections import deque
import datetime
import json
import math
import os
import threading
import time
import zipfile
import yaml

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Header, Int32, String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import Buffer, TransformException, TransformListener

from lap_planner.avoidance import LocalAvoidance
from lap_planner.build import BuildError, build_params_from, build_repeat_path
from lap_planner.corridor import GridMap
from lap_planner.course_archive import map_file_for, save_course
from lap_planner.map_preview import map_png_for, save_map_png
from lap_planner.premapped import (APPROACH, DISPARITY, MAP, REQUEST, STOP, OdomFallback,
                                  PremappedSupervisor, SupervisorParams, pose_in_map)
from lap_planner.fsm import BUILD, REPEAT, WAIT_START, LapFSM
from lap_planner.recorder import LapRecorder
from lap_planner.reference import lap_from_graph
from lap_planner.steering_lookup import SteeringLookup
from lap_planner.tracker import PathTracker, TrackerParams, wrap_angle


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def make_path(points, frame, stamp):
    msg = Path()
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    n = len(pts)
    for i, (x, y) in enumerate(pts):
        nx, ny = pts[(i + 1) % n] if n > 1 else (x + 1.0, y)
        yaw = math.atan2(ny - y, nx - x)
        ps = PoseStamped()
        ps.header = msg.header
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.z = math.sin(yaw / 2.0)
        ps.pose.orientation.w = math.cos(yaw / 2.0)
        msg.poses.append(ps)
    return msg


class LapPlanner(Node):
    def __init__(self):
        super().__init__('lap_planner')
        dp = self.declare_parameter
        f = lambda n, v: float(dp(n, float(v)).value)  # noqa: E731
        self.enable_repeat = bool(dp('enable_repeat', False).value)
        self.course_mode = str(dp('course_mode', 'online').value)
        self.scan_range = float(dp('planner_scan_range', 4.0).value)
        # false면 1바퀴를 돌아도 경로를 자동으로 만들지 않는다 (연속 매핑: 지도만 저장하고 build_course로 만든다)
        self.auto_build = bool(dp('auto_build', True).value)
        self.save_lock = threading.Lock()     # 자동·요청 저장이 겹쳐도 한 번에 하나씩 (늦게 끝난 옛 지도가 덮어쓰지 않게)
        self.save_seq = 0
        self.loop_closures = None
        self.course_file = os.path.expanduser(str(dp('course_file', '~/.ros/courses/track.zip').value))
        self.snapshot = None
        self.map_frame = str(dp('map_frame', 'map').value)
        self.base_frame = str(dp('base_frame', 'base_link').value)
        scan_topic = str(dp('scan_topic', '/scan').value)
        self.debug_dir = os.path.expanduser(str(dp('debug_dir', '~/.ros/lap_planner').value))
        self.rate_hz = f('rate_hz', 40.0)
        self.map_wait = f('map_wait', 2.5)
        self.lane_path_timeout = f('lane_path_timeout', 0.25)
        self.localization_max_age = f('localization_max_age', 0.5)
        self.scan_max_age = f('scan_max_age', 0.5)
        self.recorder = LapRecorder(f('record_ds', 0.05), f('min_lap_length', 15.0), f('gate_half_width', 1.0))
        self.bp = build_params_from(f)
        self.tp = TrackerParams(
            wheelbase=self.bp.wheelbase, max_steer=self.bp.max_steer, predict_t=f('predict_t', 0.1),
            q_l1=f('q_l1', 0.5), m_l1=f('m_l1', 0.3), l1_min=f('l1_min', 0.5), l1_max=f('l1_max', 2.0),
            car_half_width=self.bp.car_half_width,
            lane_margin=f('lane_check_margin', self.bp.car_half_width + 0.05),
            tf_max_age=f('tf_max_age', 0.2), max_lateral=f('max_lateral', 0.30),
            max_heading_deg=f('max_heading_deg', 35.0), max_jump=f('max_jump', 0.30),
            reengage_time=f('reengage_time', 1.0), reengage_lateral=f('reengage_lateral', 0.15),
            obstacle_min_points=int(dp('obstacle_min_points', 3).value),
            obstacle_known_tol=f('obstacle_known_tol', 0.10))
        if self.course_mode == 'saved':
            self.stop_on_localization_loss = bool(dp('stop_on_localization_loss', True).value)
            self.odom_frame = str(dp('odom_frame', 'odom').value)
            self.odom_max_age = f('odom_max_age', 0.2)
            self.odom_sample = None
            self.duct_line = None
            self.gap_count = 0
            self.gap_stamp = None
            self.gap_steer = 0.0
            self.pending_scans = deque(maxlen=16)
            self.scan_received_stamp = None
            self.odom_fallback = OdomFallback(
                f('odom_fallback_time', 1.0), f('odom_fallback_distance', 0.8),
                f('odom_recovery_max_shift', 0.20), math.radians(f('odom_recovery_max_heading_deg', 10.0)))
            self.using_odom_fallback = False
            self.tp.speed_step = self.bp.a_acc * max(self.tp.predict_t, 1.0 / self.rate_hz)
            # premapped는 MAP 제어기 하나로 달린다. 추종기 자체의 해제 조건(횡오차·방향·점프·TF·재진입)은 쓰지 않고,
            # 위치 추정·장애물·회피 경로 상태에 따라 PremappedSupervisor가 MAP / 접근 / Disparity / 정지를 정한다.
            for key, value in (('max_lateral', math.inf), ('max_heading_deg', 180.0), ('max_jump', math.inf),
                               ('tf_max_age', math.inf), ('reengage_time', 0.0), ('reengage_lateral', math.inf)):
                setattr(self.tp, key, value)
            self.supervisor = PremappedSupervisor(SupervisorParams(
                near_distance=f('approach_near_distance', 0.8), hold_distance=f('approach_hold_distance', 0.0),
                handoff_time=f('handoff_time', 0.5),
                rejoin_margin=f('rejoin_margin', 0.5), rejoin_lateral=f('rejoin_lateral', 0.20),
                rejoin_heading_deg=f('rejoin_heading_deg', 20.0)))
            wall_margin = f('detour_wall_margin', -1.0)     # 음수 = 경로 생성 여유(car_half_width + safety_margin)
            block_margin = f('detour_block_margin', -1.0)   # 음수 = 추종기 obstacle_margin
            body_front = f('detour_body_front', -1.0)       # 음수 = 차체 모서리 검사 안 함
            speed_ratio = f('detour_speed_ratio', 0.0)      # 0이면 기존 detour_speed [m/s] 사용
            self.avoid_args = dict(corner_extension=f('detour_corner_extension', 0.0),
                                   lookahead=f('detour_lookahead', 3.5),
                                   accept_lateral=f('detour_accept_lateral', 0.20),
                                   curvature_ratio=f('detour_curvature_ratio', 1.0),
                                   detour_speed=f('detour_speed', 1.0), detour_l1=f('detour_l1', 0.3),
                                   detour_speed_ratio=speed_ratio or None,
                                   obstacle_margin=f('detour_obstacle_margin', 0.15),
                                   wall_margin=None if wall_margin < 0 else wall_margin,
                                   cell_pad=f('detour_cell_pad', 0.04),
                                   block_margin=None if block_margin < 0 else block_margin,
                                   obstacle_depth=f('detour_obstacle_depth', 0.0),
                                   rejoin_distance=f('detour_rejoin_distance', 1.8),
                                   body=None if body_front < 0 else (f('detour_body_rear', 0.08), body_front),
                                   cluster_gap=f('detour_cluster_gap', 0.5), opt_timeout=f('detour_opt_timeout', 0.15))
            # 회피 계획에 쓰는 지도의 벽 팽창 칸 수. 기본 1칸(경로 생성과 같음)은 여유에 5~7 cm를 더 붙인다
            self.detour_map_inflate = int(dp('detour_map_inflate', 1).value)
            self.tp.start_speed = self.bp.v_min_repeat     # 멈춘 차도 출발하도록 최소 명령 속도 (기본 0.8 m/s)
        lut_path = os.path.expanduser(str(dp('steering_lut_csv', '').value))
        self.steering_lookup = None
        if self.enable_repeat:
            try:
                self.steering_lookup = (SteeringLookup.from_csv(lut_path) if lut_path else
                                        SteeringLookup.kinematic(self.bp.wheelbase, self.bp.max_steer,
                                                                 self.bp.v_cap))
                self.get_logger().info(f'MAP 조향 LUT: {lut_path or "자전거 모델"}')
            except (OSError, ValueError) as exc:
                self.enable_repeat = False
                self.get_logger().error(f'조향 LUT 로드 실패 → 반응형 주행 유지: {exc}')
        self.fsm = LapFSM(self.enable_repeat, f('start_speed', 0.3))

        self.tf_buffer = Buffer()
        self.tf_node = None
        if self.course_mode == 'saved':
            # The stamped scan needs both odom→base and map→odom history.
            # Service /tf independently while the planner processes a control tick.
            tf_name = self.get_name() + '_tf'
            self.tf_node = Node(tf_name, namespace=self.get_namespace(), context=self.context,
                                cli_args=['--ros-args', '-r', '__node:=' + tf_name],
                                start_parameter_services=False)
        self.tf_listener = TransformListener(self.tf_buffer, self.tf_node or self)

        self.speed = 0.0
        self.steer = 0.0
        self.mode = ''
        self.map_msg = None
        self.reference_msg = None
        self.localization_ok = False
        self.localization_stamp = None
        self.correction_not_before = None
        self.scan_xy = None
        self.scan_stamp = None
        self.pose_reset_stamp = None
        self.reanchor_recorder = False
        self.pub_observed = self.create_publisher(MarkerArray, '/lap_planner/observed_obstacles', 1)
        self.last_observed_display = -math.inf
        self.avoidance = None
        self.selected_tracker = None
        self.avoidance_waiting = False
        self.lane_paths = {}
        self.tracker = None
        self.build_req_t = None
        self.build_thread = None
        self.build_out = None                # (ok, result or reason)
        self.build_lock = threading.Lock()

        # Saved-course decisions use the latest absolute odometry pose.
        if self.course_mode == 'saved':
            # Service absolute poses independently of expensive scan and planning callbacks.
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.tf_node.create_subscription(Odometry, '/odom', self.on_odom, qos)
        else:
            self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_drive, 20)
        self.create_subscription(String, '/mode', self.on_mode, 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, latched)
        self.create_subscription(Path, '/track_slam/reference', self.on_reference, latched)
        self.create_subscription(Bool, '/track_slam/localization_ok', self.on_localization, 10)
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        if self.course_mode != 'saved':
            self.create_subscription(Path, '/lane/left_path', lambda msg: self.on_lane_path(1, msg), 10)
            self.create_subscription(Path, '/lane/right_path', lambda msg: self.on_lane_path(-1, msg), 10)
        self.pub_path = self.create_publisher(Path, '/lap_planner/path', latched)
        self.pub_rec = self.create_publisher(Path, '/lap_planner/recorded_path', QoSProfile(depth=1))
        self.pub_state = self.create_publisher(String, '/lap_planner/state', 10)
        self.pub_lap = self.create_publisher(Int32, '/lap', 10)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, '/repeat/drive', 10)
        self.pub_active = self.create_publisher(Bool, '/repeat/active', 10)
        self.pub_request = self.create_publisher(String, '/lap_planner/request', 10)   # premapped 상태 → mode_manager
        self.control_source = None      # mode_manager가 고른 명령 출처 (joy_hold = 조이스틱이 주행을 막음)
        self.create_subscription(String, '/source', lambda m: setattr(self, 'control_source', m.data), 10)

        if self.course_mode in ('mapping', 'saved'):
            from track_slam.msg import FrozenCourse
            if self.course_mode == 'mapping':
                self.create_subscription(FrozenCourse, '/track_slam/course_snapshot',
                                         self.on_snapshot, latched)
                # 폐합이 검증되지 않은 초안: 지도만 저장하고 경로는 만들지 않는다 (나중에 build_course로 시도)
                self.create_subscription(FrozenCourse, '/track_slam/course_draft',
                                         self.on_draft, latched)
                self.create_subscription(Int32, '/track_slam/loop_closures',
                                         lambda m: setattr(self, 'loop_closures', int(m.data)), latched)
                self.get_logger().info(f'매핑: 지도는 {map_file_for(self.course_file)}, '
                                       f'경로까지 성공하면 {self.course_file}에 저장')
            else:
                from lap_planner.course_archive import load_course
                if not self.enable_repeat:
                    raise ValueError('저장 코스 주행에는 MAP 제어기가 필요합니다')
                course, path, speeds = load_course(self.course_file, self.map_frame)
                if dp('early_duct_handoff', False).value:
                    # The measured A-D line joins the duct mouths. B is on the tape side.
                    with zipfile.ZipFile(os.path.expanduser(self.course_file)) as archive:
                        meta = yaml.safe_load(archive.read('meta.yaml')) if 'meta.yaml' in archive.namelist() else {}
                    points = (meta or {}).get('tape_survey', {}).get('points_map_m', {})
                    if all(name in points for name in ('A', 'B', 'D')):
                        a, b, end = (np.asarray(points[name], dtype=float) for name in ('A', 'B', 'D'))
                        edge = end - a
                        normal = np.array([-edge[1], edge[0]])
                        if np.linalg.norm(normal) > 0 and np.dot(b-a, normal) != 0:
                            normal *= np.sign(np.dot(b-a, normal)) / np.linalg.norm(normal)
                            self.duct_line = a, normal
                            self.create_subscription(AckermannDriveStamped, '/duct/gap_preview', self.on_gap_preview, 5)
                grid = GridMap.from_msg(course.grid)
                self.install_tracker(path, np.minimum(speeds, self.bp.v_cap), grid)
                avoid_grid = (grid if self.detour_map_inflate == 1 else
                              GridMap.from_msg(course.grid, inflate_cells=self.detour_map_inflate))
                self.avoidance = LocalAvoidance(self.tracker, avoid_grid, self.bp, **self.avoid_args)
                self.create_subscription(Header, '/track_slam/pose_reset', self.on_pose_reset, 10)
                self.fsm.load_course()
                self.course_pub = self.create_publisher(FrozenCourse, '/track_slam/course_snapshot', latched)
                self.course_pub.publish(course)
                self.get_logger().info(f'저장 코스 로드 완료: {len(path)}개 웨이포인트, {self.course_file}')

        self.tick = 0
        self.diag = {'step': 0.0, 'scan': 0.0, 'loc': 0.0, 'odom': 0.0}   # 5 s 로그 사이 최대값: 주기 처리 시간, 스캔·위치 추정 나이
        self.t_last_slow = 0.0
        self.t_last_tfwarn = 0.0
        self.active_time = 0.0
        self.create_timer(1.0 / self.rate_hz, self.step)
        self.get_logger().info(
            f'lap_planner 시작: 반복 주행 {"켬" if self.enable_repeat else "끔"}, '
            f'margin {self.bp.margin:.2f} m, v_cap {self.bp.v_cap} m/s')

    # ------------------------------------------------------------------ 입력
    def on_odom(self, msg):
        self.speed = float(msg.twist.twist.linear.x)
        if self.course_mode == 'saved':
            p = msg.pose.pose.position
            pose = (p.x, p.y, yaw_of(msg.pose.pose.orientation))
            if (msg.header.frame_id == self.odom_frame and msg.child_frame_id == self.base_frame
                    and all(map(math.isfinite, (*pose, self.speed)))):
                self.odom_sample = (Time.from_msg(msg.header.stamp), pose)
            else:
                self.odom_sample = None

    def on_drive(self, msg):
        self.steer = float(msg.drive.steering_angle)

    def on_mode(self, msg):
        self.mode = msg.data

    def on_lane_path(self, side, msg):
        if msg.header.frame_id != self.base_frame:
            self.lane_paths.pop(side, None)
            return
        points = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses], dtype=float).reshape(-1, 2)
        points = points[np.isfinite(points).all(axis=1)]
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.lane_paths[side] = (stamp, points[np.argsort(points[:, 0])])

    def on_snapshot(self, msg):
        self.snapshot = msg
        # 연속 매핑에서는 루프가 한 번이라도 닫혔는지로 폐합 여부를 기록한다
        closed = True if self.loop_closures is None else self.loop_closures > 0
        self.save_map_async(msg, closed=closed)

    def on_draft(self, msg):
        self.save_map_async(msg, closed=False)

    def save_map_async(self, course, closed):
        """확정(또는 초안) 지도를 경로 생성과 별개로 바로 저장한다. 경로 생성이 실패·시간 초과여도 지도는 남는다."""
        p0 = self.recorder.p0
        if p0 is None and course.reference.poses:
            p0 = (course.reference.poses[0].pose.position.x, course.reference.poses[0].pose.position.y)
        meta = {
            'closed': bool(closed),
            'start_xy': [float(p0[0]), float(p0[1])] if p0 is not None else None,
            'min_lap_length': float(self.recorder.min_lap_length),
            'saved_at': datetime.datetime.now().isoformat(timespec='seconds'),
            'keyframes': len(course.reference.poses),
        }
        if self.loop_closures is not None:
            meta['loop_closures'] = int(self.loop_closures)
        map_file = map_file_for(self.course_file)
        self.save_seq += 1
        seq = self.save_seq

        def work():
            try:
                with self.save_lock:
                    if seq != self.save_seq:      # 기다리는 동안 더 새 지도가 들어왔으면 그것만 저장
                        return
                    save_course(map_file, course, meta=meta)
                    try:      # 미리보기 PNG는 실패해도 지도 저장에 영향 없게
                        note = f'keyframes {meta["keyframes"]}' + (
                            f', loop closures {self.loop_closures}' if self.loop_closures is not None else '')
                        save_map_png(map_png_for(map_file), course, meta['start_xy'], note)
                    except Exception as e:  # noqa: BLE001
                        self.get_logger().warn(f'지도 미리보기 PNG 저장 실패: {e}')
                if self.loop_closures is not None:      # 연속 매핑 자동·요청 저장
                    self.get_logger().info(
                        f'지도 저장: {map_file} (키프레임 {meta["keyframes"]}개, 루프 닫힘 {self.loop_closures}회)')
                elif closed:
                    self.get_logger().info(f'확정 지도 저장 완료: {map_file}')
                else:
                    self.get_logger().warn(
                        f'출발선 폐합이 검증되지 않아 초안 지도만 저장: {map_file}. 주행 경로는 자동으로 만들지 않는다 '
                        f'(시도: ros2 run lap_planner build_course --map {map_file})')
            except Exception as e:  # noqa: BLE001 - 저장 실패가 주행·매핑을 멈추지 않게
                self.get_logger().error(f'지도 저장 실패 ({map_file}): {e}')

        threading.Thread(target=work, daemon=True).start()

    def install_tracker(self, path, speeds, grid):
        self.tracker = PathTracker(path, speeds, self.tp,
                                   known_clearance=grid.clearance if grid is not None else None,
                                   steering_lookup=self.steering_lookup)
        self.pub_path.publish(make_path(path, self.map_frame, self.get_clock().now().to_msg()))

    def on_map(self, msg):
        self.map_msg = msg

    def on_reference(self, msg):
        self.reference_msg = msg

    def on_localization(self, msg):
        stamp = self.get_clock().now()
        if msg.data and not self.localization_ok:
            self.correction_not_before = stamp
        self.localization_ok = msg.data
        self.localization_stamp = stamp

    def display_observed(self, now, av):
        if now - self.last_observed_display < 0.1 or not self.pub_observed.get_subscription_count():
            return
        self.last_observed_display = now
        markers = MarkerArray()
        for ns, points, size, green, z in (
                ('observed', av.observed_points, 0.07, 0.63, 0.13),
                ('blocking', av.blocking_points, 0.10, 0.05, 0.22)):
            marker = Marker(ns=ns, type=Marker.POINTS)
            marker.header.frame_id = self.map_frame
            marker.header.stamp = self.scan_stamp.to_msg()
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = size
            marker.color.r, marker.color.g, marker.color.a = 1., green, 1.
            marker.lifetime.nanosec = 350000000
            marker.action = Marker.ADD if len(points) else Marker.DELETE
            marker.points = [Point(x=float(x), y=float(y), z=z) for x, y in points]
            markers.markers.append(marker)
        self.pub_observed.publish(markers)

    def on_pose_reset(self, msg):
        self.pose_reset_stamp = Time.from_msg(msg.stamp)
        self.odom_fallback.reset()
        self.gap_count, self.gap_stamp = 0, None
        self.pending_scans.clear()
        self.scan_received_stamp = None
        self.reanchor_recorder = self.recorder.started
        self.localization_ok = False
        self.scan_xy = None
        self.scan_stamp = None
        self.tracker.idx = None
        self.tracker.last_xy = None
        self.tracker.active = False
        self.tracker.healthy_since = None
        self.avoidance.reset()
        self.selected_tracker = None
        self.publish_active(False)
        self.pub_path.publish(make_path(self.tracker.P, self.map_frame, self.get_clock().now().to_msg()))

    def on_gap_preview(self, msg):
        stamp = Time.from_msg(msg.header.stamp)
        if self.gap_stamp is not None and stamp < self.gap_stamp:
            return
        steer = msg.drive.steering_angle
        if not math.isfinite(steer) or not msg.drive.speed > 0.0:
            self.gap_count = 0
        elif self.gap_stamp is None or stamp > self.gap_stamp:
            dt = self.age_since(stamp, self.gap_stamp)
            stable = dt <= 0.12 and abs(steer - self.gap_steer) <= 0.15
            self.gap_count = self.gap_count + 1 if stable else 1
            self.gap_steer = steer
        self.gap_stamp = stamp

    def duct_approach(self, station, xy, obstacle_end):
        if self.duct_line is None or obstacle_end is None:
            return False
        start, normal = self.duct_line
        # Keep the vehicle, obstacle and rejoin margin on the duct side of the survey.
        span = (obstacle_end - station) % self.tracker.L
        if span > self.tracker.L / 2 or np.dot(xy - start, normal) >= -0.45:
            return False
        return all(np.dot(self.tracker.point_at(station + ds) - start, normal) < -0.45
                   for ds in np.arange(0., span + 0.7, 0.2))

    def on_scan(self, msg):
        if self.fsm.state != REPEAT:
            self.scan_xy = None
            return
        stamp = Time.from_msg(msg.header.stamp)
        if self.pose_reset_stamp is not None and stamp < self.pose_reset_stamp:
            return
        if self.course_mode == 'saved':
            if self.scan_received_stamp is None or stamp > self.scan_received_stamp:
                self.scan_received_stamp = stamp
                self.pending_scans.append((stamp, msg))
            return
        try:
            self.scan_xy = self.project_scan(msg, self.map_frame, Time())
        except TransformException:
            self.scan_xy = None
            return
        self.scan_stamp = stamp

    def update_saved_scan(self, now_ros):
        # Keep newer scans for the next tick when their stamped TF is still in flight.
        scans = self.pending_scans
        while scans and self.age_since(now_ros, scans[0][0]) >= self.scan_max_age:
            scans.popleft()
        for stamp, msg in reversed(scans):
            if stamp > now_ros:
                continue
            try:
                xy = self.project_scan(msg, self.odom_frame, stamp)
            except TransformException:
                continue
            self.scan_xy, self.scan_stamp = xy, stamp
            break
        else:
            return
        while scans and scans[0][0] <= stamp:
            scans.popleft()

    def project_scan(self, msg, frame, stamp):
        tf = self.tf_buffer.lookup_transform(frame, msg.header.frame_id, stamp)
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.01)) & (r < min(msg.range_max, self.scan_range))
        lx, ly = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        q, t = tf.transform.rotation, tf.transform.translation
        # LiDAR가 뒤집혀 있으면(roll π) y가 반대: 3D 회전으로 정확히 변환
        R = _quat_to_rot(q.x, q.y, q.z, q.w)
        pts = np.stack([lx, ly, np.zeros_like(lx)], axis=1) @ R.T + np.array([t.x, t.y, t.z])
        return pts[:, :2]

    def pose(self):
        """→ (x, y, yaw, TF 나이 [s]) 또는 None."""
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException as e:
            now = time.monotonic()
            if now - self.t_last_tfwarn > 5.0:
                self.t_last_tfwarn = now
                self.get_logger().warn(f'TF {self.map_frame} → {self.base_frame} 없음 (track_slam 확인): {e}')
            return None
        age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
        t = tf.transform.translation
        return t.x, t.y, yaw_of(tf.transform.rotation), max(0.0, age)

    # ------------------------------------------------------------------ 경로 생성 (별도 스레드)
    def start_build(self):
        lap_tf = self.recorder.lap_xy(1)
        p0 = self.recorder.p0.copy()
        map_msg = self.map_msg
        snapshot = self.snapshot
        bp = self.bp
        graph_points = np.array([(p.pose.position.x, p.pose.position.y)
                                 for p in self.reference_msg.poses], dtype=float)
        lap_graph = lap_from_graph(graph_points, p0, self.recorder.min_lap_length)
        source = 'graph'

        def work():
            res, err = None, ''
            try:
                if lap_graph is None:
                    raise BuildError('확정 지도에서 닫힌 첫 바퀴 경로를 찾지 못함')
                grid = GridMap.from_msg(map_msg)
                res = build_repeat_path(lap_graph, p0, grid, bp,
                                        start_xy=graph_points[0] if snapshot is not None else None)
                if snapshot is not None:
                    if res.info['used_reference']:
                        raise BuildError('최적화 실패로 지도만 저장했습니다 '
                                         f'(나중에: ros2 run lap_planner build_course --map {map_file_for(self.course_file)})')
                    save_course(self.course_file, snapshot, res, meta={
                        'closed': True, 'start_xy': [float(p0[0]), float(p0[1])],
                        'min_lap_length': float(self.recorder.min_lap_length),
                        'saved_at': datetime.datetime.now().isoformat(timespec='seconds'), 'built_by': 'lap_planner_node'})
                    self.get_logger().info(f'최적 경로·목표 속도 저장 완료: {self.course_file}')
                out = (True, res)
            except BuildError as e:
                err = str(e)
                out = (False, err)
            except Exception as e:  # noqa: BLE001 - 예상 못 한 오류도 FAILED로 처리하고 주행은 계속
                err = f'예상 못 한 오류: {type(e).__name__}: {e}'
                out = (False, err)
            self.save_debug(lap_tf, lap_graph, source, p0, map_msg, res, err)
            with self.build_lock:
                self.build_out = out

        self.build_thread = threading.Thread(target=work, daemon=True)
        self.build_thread.start()
        self.get_logger().info(
            f'경로 생성 시작: 확정 지도, 그래프 노드 {len(graph_points)}개, TF 기록 {len(lap_tf)}점')

    def save_debug(self, lap_tf, lap_graph, source, p0, map_msg, res, err):
        """경로 생성 입력·결과를 debug_dir에 저장 (실차에서 실패해도 노트북에서 분석할 수 있게)."""
        if not self.debug_dir:
            return
        try:
            os.makedirs(self.debug_dir, exist_ok=True)
            d = {'lap_tf': lap_tf, 'p0': p0, 'source': np.array(source), 'error': np.array(err)}
            if lap_graph is not None:
                d['lap_graph'] = lap_graph
            if map_msg is not None:
                d['map'] = np.asarray(map_msg.data, dtype=np.int16).reshape(map_msg.info.height, map_msg.info.width)
                d['map_info'] = np.array([map_msg.info.resolution, map_msg.info.origin.position.x,
                                          map_msg.info.origin.position.y])
            if res is not None:
                d['path'], d['speeds'] = res.path, res.speeds
                d['info'] = np.array(json.dumps(res.info, default=float, ensure_ascii=False))
            name = os.path.join(self.debug_dir, f'build_{datetime.datetime.now():%Y%m%d_%H%M%S}.npz')
            np.savez_compressed(name, **d)
            self.get_logger().info(f'경로 생성 기록 저장: {name}')
        except Exception as e:  # noqa: BLE001 - 기록 실패가 주행에 영향을 주지 않게
            self.get_logger().warn(f'경로 생성 기록 저장 실패: {e}')

    def finish_build(self):
        with self.build_lock:
            out, self.build_out = self.build_out, None
        if out is None:
            return
        ok, payload = out
        if ok:
            i = payload.info
            self.get_logger().info(
                f'경로 생성 성공: {i["t_total"]:.2f} s (최적화 {i["t_optimize"]:.2f} s, {i["opt"]["nit"]}회, '
                f'{"기준선 사용" if i["used_reference"] else "SLSQP"}), 바퀴 길이 {i["lap_length"]:.1f} m, '
                f'고정 점 {i["n_fixed"]}개, 보정 점 {i["n_moved"]}개, 최소 여유 {i["min_clearance"]:.3f} m, '
                f'평활화 {i["smoothing_sigma"]:.2f} m, 최대 곡률 {i["max_curvature"]:.2f} 1/m, '
                f'곡률 비용 {i["curv_ref"]:.4f} → {i["curv_opt"]:.4f}, 속도 {i["v_min"]:.2f}~{i["v_max"]:.2f} m/s')
            self.install_tracker(payload.path, payload.speeds, payload.grid)
        else:
            action = '수동 모드 유지' if self.course_mode == 'mapping' else '반응형 주행 계속'
            self.get_logger().error(f'경로 생성 실패 → {action}: {payload}')
        self.fsm.build_finished(ok)
        self.log_state()

    # ------------------------------------------------------------------ 주기 처리
    def log_state(self):
        self.get_logger().info(f'상태: {self.fsm.state} (완료 바퀴 {self.recorder.laps})')
        self.pub_state.publish(String(data=self.fsm.state))

    def publish_active(self, active):
        self.pub_active.publish(Bool(data=bool(active)))

    def step_saved(self, now, now_ros, pose):
        """저장 코스(premapped) 한 주기: 회피 상태 → 상태 기계 → MAP 명령 또는 mode_manager 요청."""
        self.update_saved_scan(now_ros)
        sup = self.supervisor
        loc_age = self.age_since(now_ros, self.localization_stamp)
        scan_age = self.age_since(now_ros, self.scan_stamp)
        self.diag['loc'] = max(self.diag['loc'], loc_age)
        self.diag['scan'] = max(self.diag['scan'], scan_age)
        scan_ok = self.scan_xy is not None and 0 <= scan_age < self.scan_max_age
        odom = None
        odom_age = math.inf
        odom_sample = self.odom_sample
        if odom_sample is not None:
            stamp, sample = odom_sample
            # The input thread can receive a newer pose after this control tick starts.
            odom_age = self.age_since(self.get_clock().now(), stamp)
            if 0 <= odom_age < self.odom_max_age:
                odom = sample
        if odom is None and not self.odom_fallback.lost:
            self.correction_not_before = now_ros
        self.diag['odom'] = max(self.diag['odom'], odom_age)
        correction = None
        matched_at = None
        loc_fresh = 0 <= loc_age < self.localization_max_age
        pose_fresh = pose is not None and pose[3] < self.localization_max_age
        if self.localization_ok and loc_fresh and pose_fresh:
            correction = self.map_correction()
            matched_at = self.localization_stamp.nanoseconds * 1e-9
        stopped = abs(self.speed) <= sup.p.handoff_speed
        replan = self.odom_fallback.lost and (sup.state == STOP or stopped)
        # Scan readiness gates motion below. A transient scan STOP must not latch
        # out valid odometry after scans resume. Track limits throughout the pause.
        can_fallback = not self.stop_on_localization_loss and loc_fresh
        correction, using_odom, why = self.odom_fallback.step(
            now, odom, correction, matched_at, can_fallback, stopped)
        ready = correction is not None and scan_ok
        if not scan_ok:
            received_age = self.age_since(now_ros, self.scan_received_stamp)
            why = ('스캔 TF 변환 실패' if 0 <= received_age < self.scan_max_age else
                   f'스캔 {received_age:.2f} s 동안 수신 없음')
        elif not loc_fresh:
            why = f'위치 추정 상태 {loc_age:.2f} s 동안 수신 없음'
        elif not pose_fresh and not using_odom:
            why = 'TF map→base_link 없음 또는 오래됨'
        if using_odom != self.using_odom_fallback:
            if using_odom:
                self.get_logger().warn('[premapped] 지도 정합 무효 → 오도메트리로 경로 추종 유지')
            elif ready:
                self.get_logger().info('[premapped] 지도 재정합 확인 → MAP 위치 보정')
            self.using_odom_fallback = using_odom

        av = self.avoidance
        follow, status = self.selected_tracker or self.tracker, 'clear'
        station = lateral = heading = 0.0
        if ready:
            if replan and not using_odom:
                av.reset()
                self.tracker.idx = None
            x, y, yaw = pose_in_map(odom, correction)
            # 지도 보정이 바뀌어도 차량 자세와 스캔을 같은 보정으로 지도 좌표에 옮긴다.
            dx, dy, ang = correction
            c, s = math.cos(ang), math.sin(ang)
            scan = self.scan_xy @ np.array([[c, s], [-s, c]]) + (dx, dy)
            follow, status = av.update(now, (x, y), scan, yaw=yaw)
            self.display_observed(now, av)
            station, lateral, path_yaw = av.station((x, y))
            heading = wrap_angle(yaw - path_yaw)
        if av.failure_note:
            self.get_logger().info(f'[premapped] {av.failure_note}')
            av.failure_note = None
        stuck_end = ((av.entry_s + av.exit_distance) if av.detour is not None else station + 0.3) % self.tracker.L
        duct = (ready and not using_odom and status == 'blocked' and
                self.duct_approach(station, (x, y), av.obstacle_end_s))
        early_gap = (duct and av.block_distance is not None and 0 < av.block_distance <= 1.6
                     and self.gap_count >= 3 and 0 <= self.age_since(now_ros, self.gap_stamp) <= 0.15)
        state, cap, changed = sup.step(now, ready, status, av.block_distance, av.obstacle_end_s, self.speed,
                                       station, lateral, heading, self.tracker.L, why,
                                       can_move=self.control_source != 'joy_hold', stuck_end_s=stuck_end,
                                       allow_disparity=not using_odom, early_gap=early_gap,
                                       failed_obstacle_end_s=av.failed_obstacle_end_s if ready else None)
        if changed:
            self.get_logger().info(f'[premapped] → {state}: {changed}')
            if state != DISPARITY and self.selected_tracker is not None:
                self.selected_tracker.idx = None      # Disparity·정지 뒤에는 가까운 점을 전체에서 다시 찾는다
            if state == DISPARITY:
                # 이 회피 경로로 진행하지 못해 넘겼으므로 버린다. MAP 복귀는 (후진하며) 새로 만든 경로로만 한다.
                # 버리지 않으면 같은 경로가 '멈춘 상태에서 SQP 경로 있음'으로 곧바로 MAP을 다시 불러 1초마다 반복했다.
                self.avoidance.reset()
        self.pub_request.publish(String(data='approach_gap' if state == APPROACH and duct else REQUEST[state]))
        if state not in (MAP, APPROACH):
            self.publish_active(False)
            return
        if follow is not self.selected_tracker:
            previous, self.selected_tracker = self.selected_tracker, follow
            follow.idx = None
            self.pub_path.publish(make_path(follow.P, self.map_frame, now_ros.to_msg()))
            if follow is self.avoidance.detour:
                self.get_logger().info('SQP 회피 경로 적용')
            elif previous is not None:
                self.get_logger().info('센터라인 복귀')
        v, steer, _, _, _ = follow.step(now, x, y, yaw, self.speed, self.steer, odom_age, None)
        out = AckermannDriveStamped()
        out.header.stamp = now_ros.to_msg()
        out.header.frame_id = self.base_frame
        out.drive.speed = float(min(v, cap))
        out.drive.steering_angle = float(steer)
        self.pub_drive.publish(out)
        self.publish_active(True)
        self.active_time += 1.0 / self.rate_hz

    @staticmethod
    def age_since(now_ros, stamp):
        return (now_ros - stamp).nanoseconds * 1e-9 if stamp is not None else math.inf

    def map_correction(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.odom_frame, Time())
        except TransformException:
            return None
        stamp = Time.from_msg(tf.header.stamp)
        if not 0 <= self.age_since(self.get_clock().now(), stamp) < self.localization_max_age:
            return None
        # 재정합 신호가 새 지도 보정보다 먼저 도착할 수 있다. 다음 TF까지 기존 보정을 유지한다.
        if (self.odom_fallback.lost and self.correction_not_before is not None
                and stamp < self.correction_not_before):
            return None
        t = tf.transform
        correction = (t.translation.x, t.translation.y, yaw_of(t.rotation))
        return correction if all(map(math.isfinite, correction)) else None

    def step(self):
        t0 = time.perf_counter()
        try:
            self._step()
        finally:
            self.diag['step'] = max(self.diag['step'], time.perf_counter() - t0)

    def _step(self):
        self.tick += 1
        now_ros = self.get_clock().now()
        now = now_ros.nanoseconds * 1e-9
        pose = self.pose()
        st = self.fsm.state

        if pose is not None:
            x, y, yaw, age = pose
            if st == WAIT_START and self.fsm.should_start(self.speed):
                self.recorder.start(x, y, yaw, now, self.mode)
                self.fsm.started()
                self.get_logger().info(f'출발 감지: 출발선 ({x:.2f}, {y:.2f}), 방향 {math.degrees(yaw):.0f}°')
                self.log_state()
            elif st == REPEAT and not self.recorder.started and self.localization_ok:
                self.recorder.start(x, y, yaw, now, self.mode)
            elif self.reanchor_recorder:
                if self.localization_ok and age <= self.tp.tf_max_age:
                    self.recorder.reposition(x, y)
                    self.reanchor_recorder = False
            elif self.recorder.started and st != WAIT_START and self.tick % 2 == 0:   # 20 Hz 기록
                if self.recorder.update(x, y, yaw, now, self.mode):
                    self.get_logger().info(
                        f'🏁 {self.recorder.laps}바퀴 완료 (누적 {self.recorder.total_dist:.1f} m)')
                    self.pub_lap.publish(Int32(data=self.recorder.laps))
                    if self.auto_build and self.fsm.lap_completed(self.recorder.laps):
                        self.build_req_t = now
                        self.log_state()

        st = self.fsm.state
        if st == BUILD:
            if self.build_thread is None:
                if (self.map_msg is not None and self.reference_msg is not None
                        and self.map_msg.header.frame_id == self.reference_msg.header.frame_id == self.map_frame
                        and self.map_msg.header.stamp == self.reference_msg.header.stamp
                        and (self.course_mode != 'mapping' or (self.snapshot is not None and
                             self.snapshot.grid.header.stamp == self.map_msg.header.stamp))):
                    self.start_build()
                elif now - self.build_req_t >= self.map_wait:
                    hint = (f' (지도가 저장됐으면 나중에: ros2 run lap_planner build_course '
                            f'--map {map_file_for(self.course_file)})' if self.course_mode == 'mapping' else '')
                    self.get_logger().warn('확정 지도·경로 대기 시간 초과' + hint)
                    self.fsm.build_finished(False)
                    self.log_state()
            elif not self.build_thread.is_alive():
                self.finish_build()

        st = self.fsm.state
        if st == REPEAT and self.tracker is not None and self.avoidance is not None:
            self.step_saved(now, now_ros, pose)
        elif st == REPEAT and self.tracker is not None:
            pose_usable = (self.localization_ok and self.localization_stamp is not None
                           and 0 <= (now_ros - self.localization_stamp).nanoseconds * 1e-9
                           < self.localization_max_age)
            if pose is None or not pose_usable:
                tracker = self.selected_tracker or self.tracker
                tracker.active = False
                tracker.healthy_since = None
                self.publish_active(False)
            else:
                x, y, yaw, age = pose
                lane_edges = [
                    (side, points) for side, (stamp, points) in self.lane_paths.items()
                    if -0.05 <= now - stamp <= self.lane_path_timeout and len(points) >= 2
                ]
                tracker = self.tracker
                v, s, active, reason, changed = tracker.step(
                    now, x, y, yaw, self.speed, self.steer, age, self.scan_xy,
                    lane_edges=lane_edges, lane_required=self.mode == 'LANE')
                out = AckermannDriveStamped()
                out.header.stamp = now_ros.to_msg()
                out.header.frame_id = self.base_frame
                out.drive.speed = float(v)
                out.drive.steering_angle = float(s)
                self.pub_drive.publish(out)
                self.publish_active(active)
                if active:
                    self.active_time += 1.0 / self.rate_hz
                if changed:
                    if active:
                        self.get_logger().info('반복 주행 사용 (active)')
                    else:
                        self.get_logger().warn(f'MAP 추종 해제: {reason} (지도 위치 {x:.2f}, {y:.2f})')
        else:
            self.publish_active(False)

        if now - self.t_last_slow >= 1.0:          # 1 Hz: 상태, 바퀴, 미리보기 경로
            self.t_last_slow = now
            self.pub_state.publish(String(data=st))
            self.pub_lap.publish(Int32(data=self.recorder.laps))
            if self.recorder.started and self.course_mode != 'saved':   # 표시용. 저장 코스에선 점이 쌓여 느려진다
                self.pub_rec.publish(make_path(self.recorder.preview_xy(), self.map_frame, now_ros.to_msg()))
            if self.avoidance is not None and self.tick % int(5 * self.rate_hz) < self.rate_hz:
                d = self.diag
                self.get_logger().info(
                    f'[premapped] {self.supervisor.state} ({self.supervisor.reason}) | 최근 최대: '
                    f'주기 처리 {d["step"] * 1e3:.0f} ms, odom 나이 {d["odom"]:.2f} s, 스캔 나이 {d["scan"]:.2f} s, 위치 추정 나이 {d["loc"]:.2f} s')
                self.diag = {'step': 0.0, 'scan': 0.0, 'loc': 0.0, 'odom': 0.0}
            elif st == REPEAT and self.tracker is not None and self.tick % int(5 * self.rate_hz) < self.rate_hz:
                self.get_logger().info(
                    f'[REPEAT] {"사용" if self.tracker.active else "대기"} ({self.tracker.reason}), '
                    f'누적 사용 {self.active_time:.1f} s')


def _quat_to_rot(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def main():
    rclpy.init()
    node = LapPlanner()
    # 단일 스레드 실행기: 준비된 콜백을 한 번에 순서대로 모두 실행하므로 타이머가 구독(스캔·위치 추정)을 굶기지 않고,
    # Python 스레드끼리 GIL을 다투지 않는다. MultiThreadedExecutor에서는 콜백 분배 루프와 작업 스레드가 GIL을 다퉈
    # 주기 처리(CPU 10 ms 안팎)가 100~300 ms 걸리고, MAP 명령이 끊기거나(cmd_timeout) 입력이 밀렸다.
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    tf_executor = None
    if node.tf_node is not None:
        tf_executor = SingleThreadedExecutor(context=node.context)
        tf_executor.add_node(node.tf_node)

        def spin_tf():
            try:
                tf_executor.spin()
            except ExternalShutdownException:
                pass

        tf_thread = threading.Thread(target=spin_tf, name='lap_planner_tf')
        tf_thread.start()
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if tf_executor is not None:
            tf_executor.shutdown()
            tf_thread.join()
            tf_executor.remove_node(node.tf_node)
            node.tf_node.destroy_node()
        if node.avoidance is not None:
            node.avoidance.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
