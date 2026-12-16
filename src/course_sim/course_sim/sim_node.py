"""course_sim: 실차 없이 자율주행 스택을 돌려 보는 간이 시뮬레이터.

입력  /drive (mode_manager 출력), /sim/initialpose (RViz의 초기 자세), /sim/add_obstacle (박스 위치)
출력  TF odom→base_link, base_link→laser(static), /odom, /scan (YDLIDAR처럼 1515빔, 무효=0),
      /lane/left_path, /lane/right_path, /lane/center_path (카메라 구간에서 lane_perception 출력을 흉내)
      /sim/world (MarkerArray: 바닥·파이프·노란 테이프·박스·출발선), /sim/vehicle (차량·궤적·상태 글자)
판정  충돌(차체 외곽점이 파이프·박스 칸), 카메라 구간 차선 이탈, 출발선 통과 랩타임

차량 모델: 자전거 모델, 속도 1차 지연, 조향 속도 제한. odom에 속도 배율·자이로 바이어스 오차를 넣을 수 있다.
실제 위치(world)는 /sim/* 마커로만 보이고, 자율주행 노드는 odom·scan·차선만 받는다.
"""
import math
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Point, PointStamped, PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry, Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, Int32, String
from std_srvs.srv import Trigger
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from course_sim.track import Track

# 궤적과 상태의 색은 mode_manager가 선택한 제어 명령 출처를 따른다.
COLOR_REPEAT, COLOR_STOP = (0.15, 0.45, 1.0), (1.0, 0.2, 0.2)
COLOR_LANE, COLOR_DUCT, COLOR_NONE = (1.0, 0.85, 0.0), (0.1, 0.9, 0.3), (0.8, 0.8, 0.8)
BODY_EDGE = [(x, y) for x in np.linspace(-0.1, 0.4, 6) for y in (-0.15, 0.15)]
BODY_EDGE += [(0.4, 0.0), (-0.1, 0.0)]


CONTROLLER_LABELS = {
    'repeat': ('MAP', COLOR_REPEAT),
    'duct': ('Disparity', COLOR_DUCT),
    'lane': ('Camera lane', COLOR_LANE),
    'stop': ('STOP', COLOR_STOP),
    'joy_hold': ('JOYSTICK HOLD', COLOR_STOP),
}


def quat_yaw(yaw):
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def body_points(x, y, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([(x + c * lx - s * ly, y + s * lx + c * ly) for lx, ly in BODY_EDGE])


def color(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


class Sim(Node):
    def __init__(self):
        super().__init__('course_sim')
        dp = self.declare_parameter
        cam_end = float(dp('cam_end', -1.0).value)
        world_file = str(dp('world_file', '').value)
        if world_file:
            from course_sim.mapped_track import MappedTrack
            self.mapped = MappedTrack(world_file)
            self.track = self.mapped
        else:
            self.mapped = None
            self.track = Track(cam_start=float(dp('cam_start', -2.0).value), cam_end=cam_end if cam_end >= 0 else None,
                               pipe_gap=float(dp('pipe_gap', 0.3).value), box_seed=int(dp('box_seed', -1).value))
        self.wheelbase = float(dp('wheelbase', 0.33).value)
        self.max_steer = float(dp('max_steer', 0.4).value)
        self.speed_tau = float(dp('speed_tau', 0.2).value)
        self.steer_rate = float(dp('steer_rate', 3.0).value)
        self.odom_scale = float(dp('odom_scale', 1.0).value)
        self.gyro_bias = float(dp('gyro_bias', 0.0).value)
        self.lidar_x = float(dp('lidar_x', 0.297).value)
        self.lidar_range = float(dp('lidar_range', 6.0).value)
        self.lidar_noise = float(dp('lidar_noise', 0.01).value)
        self.start_s = float(dp('start_s', 0.0).value) % self.track.L
        self.waiting_for_pose = bool(dp('wait_for_pose', False).value)

        self.base_grid, self.gx0, self.gy0, self.gres = self.track.occupancy()
        self.grid = self.base_grid.copy()
        self.added_boxes = []           # (x, y, 긴 변 방향 [rad])
        self.box_markers = 0            # 마지막으로 낸 박스 마커 수
        # 대회 박스 실측 (2026-12-04): 0.28 x 0.20 m, 높이 0.30 m. 기본은 긴 변을 트랙 진행 방향으로 둔다.
        self.obstacle_length = float(dp('obstacle_length', 0.28).value)
        self.obstacle_width = float(dp('obstacle_width', 0.20).value)
        self.obstacle_height = float(dp('obstacle_height', 0.30).value)
        if not all(math.isfinite(v) and v > 0.0 for v in
                   (self.obstacle_length, self.obstacle_width, self.obstacle_height)):
            raise ValueError('obstacle_length·obstacle_width·obstacle_height는 양수여야 합니다.')
        coordinates = str(dp('obstacles', '').value).strip()
        if coordinates:
            for item in coordinates.split(';'):
                values = [float(v) for v in item.split(',')]
                if len(values) not in (2, 3):
                    raise ValueError(f'박스는 x,y 또는 x,y,각도(도): {item}')
                self.place_obstacle(*values[:2], *(math.radians(values[2]),) if len(values) == 3 else ())
        x, y, h = self.track.offset_point(self.start_s, 0.0)
        world_start = str(dp('world_start', 'recorded').value)
        if world_start not in ('recorded', 'path'):
            raise ValueError('world_start must be recorded or path')
        if self.mapped and self.start_s == 0.0 and world_start == 'recorded':
            x, y, h = self.mapped.start_pose
            self.start_s = float(self.track.project(x, y)[0])
        self.x, self.y, self.yaw = x, y, h                     # 실제 위치 (world)
        self.ox, self.oy, self.oyaw = x, y, h                  # odom 적분 (오차 포함)
        self.v = self.steer = self.cmd_v = self.cmd_s = 0.0
        self.t0 = time.monotonic()
        self.source = ''
        self.mode = ''
        self.lap_planner_state = ''
        self.lap_count_planner = 0
        self.collisions = 0
        self.colliding = False
        self.departures = 0
        self.lap_times = []
        self.lap_t0 = None
        self.dist_since_gate = 0.0
        self.prev_gate_s = None
        self.trail = []                                        # (x, y, source)

        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        st = TransformStamped()
        st.header.stamp = self.get_clock().now().to_msg()
        st.header.frame_id, st.child_frame_id = 'base_link', 'laser'
        st.transform.translation.x, st.transform.translation.z = self.lidar_x, 0.18   # 실차 LiDAR 높이
        st.transform.rotation.w = 1.0
        self.static_tf.sendTransform(st)

        self.create_subscription(PoseWithCovarianceStamped, '/sim/initialpose', self.on_initial_pose, 10)
        self.create_subscription(PointStamped, '/sim/add_obstacle', self.on_add_obstacle, 10)
        self.create_subscription(PointStamped, '/sim/edit_obstacle', self.on_edit_obstacle, 10)
        self.pose_hint = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.create_service(Trigger, '/sim/clear_obstacles', self.on_clear_obstacles)
        command_topic = '/teleop' if dp('profile', 'repeat').value == 'mapping' else '/drive'
        self.create_subscription(AckermannDriveStamped, command_topic, self.on_drive, 10)
        self.create_subscription(String, '/source', lambda m: setattr(self, 'source', m.data), 10)
        self.create_subscription(String, '/mode', lambda m: setattr(self, 'mode', m.data), 10)
        self.create_subscription(String, '/lap_planner/state', lambda m: setattr(self, 'lap_planner_state', m.data), 10)
        self.create_subscription(Int32, '/lap', lambda m: setattr(self, 'lap_count_planner', m.data), 10)
        self.pub_odom = self.create_publisher(Odometry, '/odom', 10)
        self.pub_scan = self.create_publisher(LaserScan, '/scan', QoSProfile(depth=5))
        self.pub_lanes = [self.create_publisher(Path, t, 10)
                          for t in ('/lane/left_path', '/lane/right_path', '/lane/center_path')]
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_world = self.create_publisher(MarkerArray, '/sim/world', latched)
        self.pub_vehicle = self.create_publisher(MarkerArray, '/sim/vehicle', QoSProfile(depth=1))

        n = 1515
        self.n_beams = n
        self.angles = -math.pi + np.arange(n) * (2.0 * math.pi / (n - 1))
        self.steps = np.arange(0.05, self.lidar_range, 0.02)
        self.rng = np.random.default_rng(0)
        self.world_markers = self.make_world_markers()
        # 노란 테이프·중심선 점 (world), 카메라가 보는 범위만 골라 차 기준으로 바꿔 발행
        if self.mapped:
            self.lane_world = self.mapped.lane_world
        else:
            lane_s = np.concatenate([np.arange(a, b, 0.05) for a, b in self.track.lane_ranges()])
            self.lane_world = [np.array([self.track.offset_point(si, d)[:2] for si in lane_s])
                               for d in (self.track.half_w, -self.track.half_w, 0.0)]

        self.create_timer(0.01, self.physics)
        self.create_timer(0.05, self.scan)
        self.create_timer(1.0 / 30.0, self.lanes)
        self.create_timer(0.05, self.publish_vehicle)
        self.create_timer(2.0, lambda: self.pub_world.publish(self.world_markers))
        self.create_timer(5.0, self.report)
        self.pub_world.publish(self.world_markers)
        if self.mapped:
            self.get_logger().info(f'저장 지도 시뮬레이션: {world_file}, 경로 {self.track.L:.2f} m, '
                                   f'시작 위치 ({x:.2f}, {y:.2f}), 방향 {math.degrees(h):.1f}°')
        else:
            boxes = ', '.join(f's={s:.1f} m {"안쪽" if d > 0 else "바깥쪽"}' for s, d in self.track.boxes)
            tr = self.track
            self.get_logger().info(
                f'course_sim 시작: 트랙 길이 {tr.L:.1f} m, 카메라 구간 s {tr.cam_start:.1f}~{tr.cam_end:.1f} m '
                f'({tr.cam_len:.1f} m, {100 * tr.cam_len / tr.L:.0f}%, 커브 포함), 테이프-파이프 간격 {tr.gap} m, '
                f'박스 [{boxes}], odom 오차 배율 {self.odom_scale} / 자이로 {self.gyro_bias} rad/s')
        if self.waiting_for_pose:
            self.get_logger().info('초기 자세 대기 중. rviz_world의 2D Pose Estimate로 위치와 방향을 지정하세요.')

    # ------------------------------------------------------------------ 점유 격자
    def occupied(self, xy):
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        c = np.floor((xy[:, 0] - self.gx0) / self.gres).astype(int)
        r = np.floor((xy[:, 1] - self.gy0) / self.gres).astype(int)
        ok = (c >= 0) & (c < self.grid.shape[1]) & (r >= 0) & (r < self.grid.shape[0])
        out = np.zeros(len(xy), dtype=bool)
        out[ok] = self.grid[r[ok], c[ok]]
        return out

    def place_obstacle(self, x, y, yaw=None):
        """박스(obstacle_length x obstacle_width)를 놓는다. yaw [rad]: 긴 변 방향, None이면 그 위치의 트랙 진행 방향."""
        if not (math.isfinite(x) and math.isfinite(y)) or (yaw is not None and not math.isfinite(yaw)):
            raise ValueError('박스 좌표·각도는 유한해야 합니다.')
        if yaw is None:
            s, _ = self.track.project(x, y)
            yaw = self.track.offset_point(float(s), 0.0)[2]
        # 칸 중심이 박스 안인 칸을 채운다. LiDAR 광선과 차체 충돌 모두 이 격자를 쓴다. 겹치는 칸을 모두 채우면
        # 박스가 실제보다 한쪽 3~4 cm 커져(격자 0.05 m) 회피 여유 시험이 실제보다 빡빡해졌다.
        c, sn = math.cos(yaw), math.sin(yaw)
        reach = 0.5 * math.hypot(self.obstacle_length, self.obstacle_width) + self.gres
        c0 = int(math.floor((x - reach - self.gx0) / self.gres))
        c1 = int(math.ceil((x + reach - self.gx0) / self.gres))
        r0 = int(math.floor((y - reach - self.gy0) / self.gres))
        r1 = int(math.ceil((y + reach - self.gy0) / self.gres))
        if not (0 <= c0 and 0 <= r0 and c1 <= self.grid.shape[1] and r1 <= self.grid.shape[0]):
            raise ValueError('박스 전체가 시뮬레이션 지도 범위 안에 있어야 합니다.')
        rows, cols = np.mgrid[r0:r1, c0:c1]
        dx = self.gx0 + (cols + 0.5) * self.gres - x
        dy = self.gy0 + (rows + 0.5) * self.gres - y
        inside = ((np.abs(c * dx + sn * dy) <= self.obstacle_length / 2)
                  & (np.abs(-sn * dx + c * dy) <= self.obstacle_width / 2))
        if not inside.any():       # 격자보다 작은 박스도 최소 한 칸
            inside[np.unravel_index(np.argmin(dx ** 2 + dy ** 2), dx.shape)] = True
        self.grid[rows[inside], cols[inside]] = True
        self.added_boxes.append((x, y, yaw))

    def on_add_obstacle(self, msg):
        if msg.header.frame_id != 'world':
            self.get_logger().warn('RViz world 창의 Publish Point로 위치를 지정하세요.')
            return
        x, y = msg.point.x, msg.point.y
        try:
            self.place_obstacle(x, y)
        except ValueError as exc:
            self.get_logger().warn(str(exc))
            return
        self.publish_world()
        self.get_logger().info(
            f'박스 추가 ({x:.2f}, {y:.2f}) m, {self.obstacle_length:.2f} x {self.obstacle_width:.2f} m, '
            f'긴 변 방향 {math.degrees(self.added_boxes[-1][2]):.0f}°')

    def on_edit_obstacle(self, msg):
        if msg.header.frame_id != 'world':
            return
        # Pick the newest box when two rotated footprints overlap.
        for i in reversed(range(len(self.added_boxes))):
            x, y, yaw = self.added_boxes[i]
            dx, dy = msg.point.x - x, msg.point.y - y
            cs, sn = math.cos(yaw), math.sin(yaw)
            if (abs(cs * dx + sn * dy) <= self.obstacle_length / 2 and
                    abs(-sn * dx + cs * dy) <= self.obstacle_width / 2):
                remaining = self.added_boxes[:i] + self.added_boxes[i + 1:]
                self.grid[:] = self.base_grid
                self.added_boxes.clear()
                for box in remaining:
                    self.place_obstacle(*box)
                self.publish_world()
                self.get_logger().info(f'박스 삭제 ({x:.2f}, {y:.2f}) m')
                return
        self.on_add_obstacle(msg)

    def on_clear_obstacles(self, request, response):
        self.grid[:] = self.base_grid
        count = len(self.added_boxes)
        self.added_boxes.clear()
        self.publish_world()
        response.success = True
        response.message = f'추가한 박스 {count}개 제거'
        return response

    def publish_world(self):
        self.world_markers = self.make_world_markers()
        self.pub_world.publish(self.world_markers)

    # ------------------------------------------------------------------ 입력·물리
    def on_initial_pose(self, msg):
        if msg.header.frame_id != 'world':
            self.get_logger().warn('초기 자세는 rviz_world의 world 좌표로 지정해야 합니다.')
            return

        pose = msg.pose.pose
        x, y = pose.position.x, pose.position.y
        q = pose.orientation
        norm = math.hypot(q.x, q.y, q.z, q.w)
        if not all(map(math.isfinite, (x, y, norm))) or norm < 1e-9:
            self.get_logger().warn('초기 위치 또는 방향이 유효하지 않습니다.')
            return
        qx, qy, qz, qw = q.x / norm, q.y / norm, q.z / norm, q.w / norm
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        pts = body_points(x, y, yaw)
        stations, side = self.track.project(pts[:, 0], pts[:, 1])
        outside = (self.mapped.crosses_lane(stations, side, 0.) if self.mapped else
                   np.abs(side) > self.track.half_w)
        if np.any(outside) or self.occupied(pts).any():
            self.get_logger().warn('차량이 트랙 안에 들어가고 벽이나 박스와 겹치지 않는 초기 자세를 지정하세요.')
            return

        station, _ = self.track.project([x], [y])
        self.start_s = float(station[0])
        self.x, self.y, self.yaw = self.ox, self.oy, self.oyaw = x, y, yaw
        self.v = self.steer = self.cmd_v = self.cmd_s = 0.0
        self.collisions = self.departures = 0
        self.colliding = self._departing = False
        self.prev_gate_s = None
        self.trail.clear()
        self.t0 = time.monotonic()
        self.publish_world()
        # 첫 스캔 전에 선택한 자세의 odom과 TF를 발행한다.
        self.publish_odometry(0.0, 0.0)
        self.lap_times.clear()
        self.lap_t0 = None
        self.dist_since_gate = 0.0
        if self.mapped:
            hint = PoseWithCovarianceStamped()
            hint.header.stamp = self.get_clock().now().to_msg()
            hint.header.frame_id = 'map'
            hint.pose = msg.pose
            self.pose_hint.publish(hint)
        self.waiting_for_pose = False
        self.get_logger().info(
            f'초기 자세 설정 ({x:.2f}, {y:.2f}), 방향 {math.degrees(yaw):.0f}°, 출발선 s={self.start_s:.2f} m')

    def on_drive(self, m):
        if self.waiting_for_pose:
            return
        self.cmd_v = float(m.drive.speed)
        self.cmd_s = max(-self.max_steer, min(self.max_steer, float(m.drive.steering_angle)))

    def physics(self):
        if self.waiting_for_pose:
            return
        dt = 0.01
        self.v += (self.cmd_v - self.v) * dt / self.speed_tau
        self.steer += max(-self.steer_rate * dt, min(self.steer_rate * dt, self.cmd_s - self.steer))
        w = self.v / self.wheelbase * math.tan(self.steer)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += w * dt
        vo = self.v * self.odom_scale
        self.ox += vo * math.cos(self.oyaw) * dt
        self.oy += vo * math.sin(self.oyaw) * dt
        self.oyaw += (w + self.gyro_bias) * dt
        self.dist_since_gate += abs(self.v) * dt

        self.publish_odometry(vo, w + self.gyro_bias)

        hit = bool(self.occupied(body_points(self.x, self.y, self.yaw)).any())
        if hit and not self.colliding:
            self.collisions += 1
            self.get_logger().error(f'💥 충돌 #{self.collisions} 위치 ({self.x:.2f}, {self.y:.2f}), '
                                    f'{time.monotonic() - self.t0:.1f} s, 명령 출처 {self.source}')
        self.colliding = hit

        sc, d = self.track.project(np.array([self.x]), np.array([self.y]))
        departed = (self.mapped.crosses_lane(sc[0], d[0], 0.15) if self.mapped else
                    self.track.in_camera(sc[0]) and abs(d[0]) > self.track.half_w - 0.15)
        if departed:
            if not getattr(self, '_departing', False):
                self.departures += 1
                self.get_logger().warn(f'차선 이탈 #{self.departures} 위치 ({self.x:.2f}, {self.y:.2f})')
            self._departing = True
        else:
            self._departing = False

        # 선택한 출발선을 진행 방향으로 통과하면 랩타임을 기록한다.
        if self.lap_t0 is None and abs(self.v) > 0.05:          # 출발 순간부터 1바퀴 시간 측정
            self.lap_t0 = time.monotonic()
            self.dist_since_gate = 0.0
        progress = (sc[0] - self.start_s + self.track.L / 2) % self.track.L - self.track.L / 2
        gate = progress if abs(progress) < 1.0 and abs(d[0]) <= (1.0 if self.mapped else self.track.half_w) else None
        if gate is not None and self.prev_gate_s is not None and self.prev_gate_s < 0.0 <= gate:
            if self.lap_t0 is not None and self.dist_since_gate > 10.0:
                t_now = time.monotonic()
                self.lap_times.append(t_now - self.lap_t0)
                self.lap_t0 = t_now
                self.get_logger().info(f'⏱ {len(self.lap_times)}바퀴 랩타임 {self.lap_times[-1]:.1f} s '
                                       f'(충돌 {self.collisions}, 차선 이탈 {self.departures})')
            self.dist_since_gate = 0.0
        self.prev_gate_s = gate
        if not self.trail or math.hypot(self.x - self.trail[-1][0], self.y - self.trail[-1][1]) > 0.05:
            _, rgb = CONTROLLER_LABELS.get(self.source, ('Waiting', COLOR_NONE))
            self.trail.append((self.x, self.y, rgb))
            if len(self.trail) > 6000:
                self.trail = self.trail[-6000:]

    # ------------------------------------------------------------------ 센서
    def publish_odometry(self, speed, yaw_rate):
        now = self.get_clock().now().to_msg()
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id, t.child_frame_id = 'odom', 'base_link'
        t.transform.translation.x, t.transform.translation.y = self.ox, self.oy
        _, _, t.transform.rotation.z, t.transform.rotation.w = quat_yaw(self.oyaw)
        self.tf.sendTransform(t)
        o = Odometry()
        o.header.stamp = now
        o.header.frame_id, o.child_frame_id = 'odom', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = self.ox, self.oy
        o.pose.pose.orientation = t.transform.rotation
        o.twist.twist.linear.x = speed
        o.twist.twist.angular.z = yaw_rate
        self.pub_odom.publish(o)

    def scan(self):
        if self.waiting_for_pose:
            return
        stamp = self.get_clock().now().to_msg()                # 위치를 읽는 순간의 시각
        lx = self.x + math.cos(self.yaw) * self.lidar_x
        ly = self.y + math.sin(self.yaw) * self.lidar_x
        a = self.angles + self.yaw
        px = lx + np.cos(a)[:, None] * self.steps[None, :]
        py = ly + np.sin(a)[:, None] * self.steps[None, :]
        hit = self.occupied(np.stack([px.ravel(), py.ravel()], axis=1)).reshape(px.shape)
        first = np.argmax(hit, axis=1)
        r = np.where(hit.any(axis=1), self.steps[first], 0.0)
        r = np.where(r > 0, r + self.rng.normal(0.0, self.lidar_noise, self.n_beams), 0.0)
        m = LaserScan()
        m.header.stamp = stamp
        m.header.frame_id = 'laser'
        m.angle_min, m.angle_max = -math.pi, math.pi
        m.angle_increment = 2.0 * math.pi / (self.n_beams - 1)
        m.range_min, m.range_max = 0.05, 30.0
        m.ranges = r.astype(np.float32).tolist()
        self.pub_scan.publish(m)

    def lanes(self):
        """노란 테이프(커브 포함) 중 차 기준 0.3~3 m, 좌우 1.5 m 안에 보이는 점 (lane_perception 흉내)."""
        if self.waiting_for_pose:
            return
        now = self.get_clock().now().to_msg()
        c, s = math.cos(self.yaw), math.sin(self.yaw)

        def visible(world):
            dx, dy = world[:, 0] - self.x, world[:, 1] - self.y
            bx, by = c * dx + s * dy, -s * dx + c * dy
            ok = (bx >= 0.3) & (bx <= 3.0) & (np.abs(by) <= 1.5)
            p = np.stack([bx[ok], by[ok]], axis=1)
            return p[np.argsort(p[:, 0])] if len(p) else p

        left, right, center = (visible(w) for w in self.lane_world)
        if len(left) < 5 and len(right) < 5:
            center = np.zeros((0, 2))
        for pub, pts in zip(self.pub_lanes, (left, right, center)):
            msg = Path()
            msg.header.stamp, msg.header.frame_id = now, 'base_link'
            for x, y in pts[::2]:
                ps = PoseStamped()
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                msg.poses.append(ps)
            pub.publish(msg)

    # ------------------------------------------------------------------ 마커
    def make_world_markers(self):
        tr = self.track
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        def base(ns, mid, mtype):
            m = Marker()
            m.header.frame_id = 'world'
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        # 박스마다 방향이 달라 CUBE를 하나씩 낸다. 지운 박스 자리(이전에 낸 id)는 DELETE로 내린다.
        for i in range(max(len(self.added_boxes), self.box_markers)):
            box = base('added_obstacles', i, Marker.CUBE)
            if i < len(self.added_boxes):
                x, y, yaw = self.added_boxes[i]
                box.pose.position.x, box.pose.position.y = float(x), float(y)
                box.pose.position.z = self.obstacle_height / 2.0
                box.pose.orientation.z, box.pose.orientation.w = math.sin(yaw / 2.0), math.cos(yaw / 2.0)
                box.scale.x, box.scale.y, box.scale.z = self.obstacle_length, self.obstacle_width, self.obstacle_height
                box.color = color(1.0, 0.45, 0.12)
            else:
                box.action = Marker.DELETE
            ma.markers.append(box)
        self.box_markers = len(self.added_boxes)

        if self.mapped:
            # Publish Point needs a surface to pick in the world window.
            floor = base('floor', 0, Marker.CUBE)
            floor.scale.x = self.grid.shape[1] * self.gres
            floor.scale.y = self.grid.shape[0] * self.gres
            floor.scale.z = 0.01
            floor.pose.position.x = float(self.gx0 + floor.scale.x / 2.0)
            floor.pose.position.y = float(self.gy0 + floor.scale.y / 2.0)
            floor.pose.position.z = -0.015
            floor.color = color(0.28, 0.28, 0.30)
            ma.markers.append(floor)
            rows, cols = np.nonzero(self.base_grid)
            walls = self.mapped.origin + (np.column_stack((cols, rows)) + 0.5) * self.gres
            for name, points, col, height in (
                    ('mapped_walls', walls, color(.65, .65, .68), .12),
                    ('mapped_lanes', np.vstack(self.mapped.lane_world[:2]), color(1., .85, .05), .006)):
                marker = base(name, 0, Marker.CUBE_LIST)
                marker.scale.x = marker.scale.y = self.gres
                marker.scale.z = height
                marker.color = col
                marker.points = [Point(x=x, y=y, z=height / 2) for x, y in points]
                ma.markers.append(marker)
            gate = base('start_line', 0, Marker.LINE_LIST)
            gate.scale.x, gate.color = .04, color(1., 1., 1.)
            for side in (-.4, .4):
                x, y, _ = tr.offset_point(self.start_s, side)
                gate.points.append(Point(x=x, y=y, z=.01))
            ma.markers.append(gate)
            return ma

        floor = base('floor', 0, Marker.CUBE)
        floor.pose.position.z = -0.01
        floor.scale.x, floor.scale.y, floor.scale.z = 2 * (tr.half_s + tr.R + 2.0), 2 * (tr.R + 2.0), 0.01
        floor.color = color(0.33, 0.33, 0.35)
        ma.markers.append(floor)

        # 덕트 파이프: 주름관처럼 보이게 작은 구를 촘촘히 (SPHERE_LIST)
        pid = 0
        for s0, s1 in tr.pipe_ranges():
            ss = np.arange(s0, s1, 0.06)
            for side in (1, -1):
                m = base('duct_pipe', pid, Marker.SPHERE_LIST)
                pid += 1
                m.scale.x = m.scale.y = m.scale.z = tr.wall_t + 0.03
                m.color = color(0.55, 0.57, 0.6)
                for s in ss:
                    x, y, _ = tr.offset_point(s, side * (tr.half_w + tr.wall_t / 2))
                    m.points.append(Point(x=x, y=y, z=(tr.wall_t + 0.03) / 2))
                ma.markers.append(m)
        # 노란 테이프 (카메라 구간)
        lid = 0
        for side in (1, -1):
            m = base('lane_tape', lid, Marker.LINE_STRIP)
            lid += 1
            m.scale.x = 0.05
            m.color = color(1.0, 0.85, 0.05)
            for s0, s1 in tr.lane_ranges():
                for s in np.arange(s0, s1 + 1e-9, 0.1):
                    x, y, _ = tr.offset_point(s, side * tr.half_w)
                    m.points.append(Point(x=x, y=y, z=0.002))
            ma.markers.append(m)
        # 박스
        for i, (s, d) in enumerate(tr.boxes):
            m = base('box', i, Marker.CUBE)
            x, y, h = tr.offset_point(s, d)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, tr.box_size / 2
            _, _, m.pose.orientation.z, m.pose.orientation.w = quat_yaw(h)
            m.scale.x = m.scale.y = m.scale.z = tr.box_size
            m.color = color(0.95, 0.5, 0.1)
            ma.markers.append(m)
        # 출발선
        m = base('start_line', 0, Marker.LINE_LIST)
        m.scale.x = 0.04
        m.color = color(1.0, 1.0, 1.0)
        for d in (-tr.half_w, tr.half_w):
            x, y, _ = tr.offset_point(self.start_s, d)
            m.points.append(Point(x=x, y=y, z=0.003))
        ma.markers.append(m)
        label = base('label', 0, Marker.TEXT_VIEW_FACING)
        label.pose.position.x, label.pose.position.y, label.pose.position.z = 0.0, -tr.R - tr.half_w - 0.5, 0.3
        label.scale.z = 0.3
        label.color = color(1.0, 0.9, 0.3)
        label.text = 'Camera section (yellow tape)'
        ma.markers.append(label)
        label2 = base('label', 1, Marker.TEXT_VIEW_FACING)
        label2.pose.position.x, label2.pose.position.y, label2.pose.position.z = 0.0, tr.R + tr.half_w + 0.5, 0.3
        label2.scale.z = 0.3
        label2.color = color(0.8, 0.85, 1.0)
        label2.text = 'LiDAR section (duct pipes)'
        ma.markers.append(label2)
        return ma

    def publish_vehicle(self):
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        c, s = math.cos(self.yaw), math.sin(self.yaw)

        def base(ns, mid, mtype):
            m = Marker()
            m.header.frame_id = 'world'
            m.header.stamp = stamp
            m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        def at(lx, ly, z):
            return self.x + c * lx - s * ly, self.y + s * lx + c * ly, z

        body = base('car', 0, Marker.CUBE)
        body.pose.position.x, body.pose.position.y, body.pose.position.z = at(0.165, 0.0, 0.08)
        _, _, body.pose.orientation.z, body.pose.orientation.w = quat_yaw(self.yaw)
        body.scale.x, body.scale.y, body.scale.z = 0.5, 0.26, 0.08
        body.color = color(1.0, 0.15, 0.15) if self.colliding else color(0.15, 0.35, 0.85)
        ma.markers.append(body)
        # 바퀴 (앞바퀴는 조향각만큼 돌림)
        for i, (lx, ly, front) in enumerate(((0.0, 0.14, False), (0.0, -0.14, False),
                                             (self.wheelbase, 0.14, True), (self.wheelbase, -0.14, True))):
            w = base('car', 1 + i, Marker.CYLINDER)
            w.pose.position.x, w.pose.position.y, w.pose.position.z = at(lx, ly, 0.05)
            yaw = self.yaw + (self.steer if front else 0.0)
            sy, cy = math.sin(yaw / 2), math.cos(yaw / 2)
            s45 = c45 = math.sqrt(0.5)                         # 원기둥 축을 옆(y)으로 눕힘
            w.pose.orientation.x, w.pose.orientation.y = cy * s45, sy * s45
            w.pose.orientation.z, w.pose.orientation.w = sy * c45, cy * c45
            w.scale.x = w.scale.y = 0.1
            w.scale.z = 0.05
            w.color = color(0.05, 0.05, 0.05)
            ma.markers.append(w)
        lidar = base('car', 5, Marker.CYLINDER)
        lidar.pose.position.x, lidar.pose.position.y, lidar.pose.position.z = at(self.lidar_x, 0.0, 0.16)
        lidar.scale.x = lidar.scale.y = 0.08
        lidar.scale.z = 0.06
        lidar.color = color(0.1, 0.1, 0.1)
        ma.markers.append(lidar)

        # 궤적: 파랑 MAP, 초록 Disparity, 노랑 카메라 차선 제어, 빨강 정지
        trail = base('trail', 0, Marker.LINE_STRIP)
        trail.scale.x = 0.03
        for x, y, col in self.trail:
            trail.points.append(Point(x=x, y=y, z=0.01))
            trail.colors.append(color(*col, 0.9))
        if len(trail.points) >= 2:
            ma.markers.append(trail)

        txt = base('status', 0, Marker.TEXT_VIEW_FACING)
        txt.pose.position.z = 1.2
        txt.scale.z = 0.35
        controller, rgb = CONTROLLER_LABELS.get(self.source, ('Waiting', COLOR_NONE))
        txt.color = color(*rgb)
        laps = ' / '.join(f'{t:.1f}s' for t in self.lap_times) or '-'
        txt.text = (f'controller: {controller}   section: {self.mode or "-"}   lap_planner: {self.lap_planner_state or "-"} (laps {self.lap_count_planner})\n'
                    f'lap times: {laps}   speed {self.v:.2f} m/s\n'
                    f'collisions: {self.collisions}   lane departures: {self.departures}')
        if self.waiting_for_pose:
            txt.text = 'Choose a start position and direction with 2D Pose Estimate'
        ma.markers.append(txt)
        legend = base('status', 1, Marker.TEXT_VIEW_FACING)
        legend.pose.position.z, legend.pose.position.y = 0.6, -0.8
        legend.scale.z = 0.22
        legend.color = color(0.85, 0.85, 0.85)
        legend.text = 'Trail: blue MAP / green Disparity / yellow camera lane / red stop'
        ma.markers.append(legend)
        self.pub_vehicle.publish(ma)

    def report(self):
        self.get_logger().info(
            f'[sim {time.monotonic() - self.t0:.0f}s] 위치 ({self.x:.2f}, {self.y:.2f}) {self.v:.2f} m/s, '
            f'출처 {self.source or "-"}, 바퀴 {len(self.lap_times)}, 충돌 {self.collisions}, 차선 이탈 {self.departures}')


def main():
    rclpy.init()
    node = Sim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
