"""mode_manager: /scan, /lane/ok, /duct/drive, /lane/drive (+ /repeat/drive, /repeat/active) → /drive (하나만), /mode, /source
/drive를 내보내는 노드는 이것 하나뿐이어야 한다 (ackermann_mux가 /teleop보다 낮은 우선순위로 받음).

조이스틱 안전장치(require_joystick, 기본 켬): joy_teleop의 /joy_teleop/mode가 'autonomous'이고 joy_timeout 안에
들어올 때만 주행 명령을 내보낸다. 그 외(NEUTRAL/MANUAL/STOP, 조이스틱 없음·끊김)에는 속도 0을 보낸다.
조이스틱이 없으면 /teleop도 없어 mux가 /drive를 통과시키므로, 이 장치가 없으면 실행하자마자 출발한다."""
import time
import math

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, Header, String
from visualization_msgs.msg import Marker

from mode_manager.logic import ModeLogic, Params, joystick_armed


CONTROLLER_LABELS = {
    'repeat': ('MAP', (0.35, 0.65, 1.0)),
    'duct': ('Disparity', (0.25, 1.0, 0.50)),
    'lane': ('Camera lane', (1.0, 0.85, 0.20)),
    'stop': ('STOP', (1.0, 0.35, 0.30)),
    'recover': ('REVERSE', (1.0, 0.45, 0.90)),
    'map': ('MAP', (0.35, 0.65, 1.0)),
    'approach': ('MAP (SQP retry)', (0.55, 0.55, 1.0)),
    'joy_hold': ('JOYSTICK HOLD', (1.0, 0.60, 0.25)),
}


class ModeManager(Node):
    def __init__(self):
        super().__init__('mode_manager')
        d = Params()
        kw = {}
        for n in ['wall_dist', 'side_from_deg', 'side_to_deg', 'wall_fraction', 'wall_fraction_strong', 'hold', 'hold_to_lane',
                  'lane_trust', 'startup_wait', 'max_steer', 'steer_rate', 'accel', 'cmd_timeout', 'rate_hz',
                  'duct_speed_limit', 'request_timeout', 'reverse_wait', 'reverse_speed', 'max_reverse', 'reverse_extra_distance',
                  'passable_confirm', 'passable_timeout', 'rear_offset', 'rear_margin', 'rear_half_width',
                  'disparity_commit', 'unpassable_time', 'min_drive_speed']:
            kw[n] = float(self.declare_parameter(n, float(getattr(d, n))).value)
        kw['max_reverse_cycles'] = int(self.declare_parameter('max_reverse_cycles', int(d.max_reverse_cycles)).value)
        kw['initial_mode'] = str(self.declare_parameter('initial_mode', d.initial_mode).value).upper()
        for n in ['use_repeat', 'repeat_in_lane', 'wait_for_repeat', 'repeat_only', 'use_request', 'limit_map_speed']:
            kw[n] = bool(self.declare_parameter(n, bool(getattr(d, n))).value)
        kw['repeat_trust'] = float(self.declare_parameter('repeat_trust', float(d.repeat_trust)).value)
        kw['lane_mode_command'] = str(self.declare_parameter('lane_mode_command', d.lane_mode_command).value).lower()
        if kw['lane_mode_command'] not in ('lane', 'duct'):
            raise ValueError(f"lane_mode_command는 'lane' 또는 'duct' (받은 값: {kw['lane_mode_command']})")
        self.p = Params(**kw)
        self.scan_timeout = float(self.declare_parameter('scan_timeout', 0.25).value)
        self.require_speed_limit = bool(self.declare_parameter('require_speed_limit', False).value)
        self.require_joystick = bool(self.declare_parameter('require_joystick', True).value)
        self.joy_timeout = float(self.declare_parameter('joy_timeout', 0.5).value)
        joy_mode_topic = self.declare_parameter('joy_mode_topic', '/joy_teleop/mode').value
        self.joy_mode, self.joy_mode_t = None, -1e9
        self.last_armed = None

        self.logic = ModeLogic(self.p)
        if self.p.reverse_extra_distance > 0:
            self.create_subscription(Odometry, '/odom', self.on_recovery_pose, qos_profile_sensor_data)
        self.scan, self.scan_t = None, -1e9
        self.duct, self.duct_t = None, -1e9
        self.lane, self.lane_t = None, -1e9
        self.repeat, self.repeat_t = None, -1e9
        self.speed_limit, self.speed_limit_t = 0.0, -1e9
        self.create_subscription(LaserScan, self.declare_parameter('scan_topic', '/scan').value,
                                 self.on_scan, qos_profile_sensor_data)
        self.create_subscription(AckermannDriveStamped, '/duct/drive', self.on_duct, 10)
        if self.p.lane_mode_command == 'lane':
            self.create_subscription(AckermannDriveStamped, '/lane/drive', self.on_lane, 10)
        self.create_subscription(Bool, '/lane/ok', self.on_lane_ok, 10)
        self.create_subscription(AckermannDriveStamped, '/repeat/drive', self.on_repeat, 10)
        self.create_subscription(Bool, '/repeat/active', self.on_repeat_active, 10)
        if self.p.wait_for_repeat:
            self.create_subscription(Header, '/track_slam/pose_reset', self.on_pose_reset, 10)
        self.request, self.request_t = None, -1e9
        self.passable, self.passable_t = False, -1e9
        if self.p.use_request:
            # premapped: lap_planner 상태 기계의 요청과 Disparity 통과 가능 여부로 명령을 고른다
            self.create_subscription(String, '/lap_planner/request', self.on_request, 10)
            self.create_subscription(Bool, '/duct/passable', self.on_passable, 10)
        if self.require_speed_limit:
            self.create_subscription(Float32, '/control/speed_limit', self.on_speed_limit, 10)
        if self.require_joystick:
            self.create_subscription(String, joy_mode_topic, self.on_joy_mode, 10)
        self.pub = self.create_publisher(AckermannDriveStamped, '/drive', 10)
        self.mode_pub = self.create_publisher(String, '/mode', 10)
        self.source_pub = self.create_publisher(String, '/source', 10)
        self.status_pub = self.create_publisher(Marker, '/control/controller_status', 5)
        self.last_source = None
        self.create_timer(1.0 / self.p.rate_hz, self.step)
        self.t0 = time.monotonic()
        self.count = 0
        self.get_logger().info(
            f'mode_manager 시작: 처음 모드 {self.p.initial_mode}, 반복 주행 {"사용" if self.p.use_repeat else "안 씀"}'
            f'{" (LANE 포함)" if self.p.use_repeat and self.p.repeat_in_lane else ""}, '
            f'카메라 구간 반응형 명령 /{self.p.lane_mode_command}/drive')
        if self.require_joystick:
            self.get_logger().info(
                f'조이스틱 안전장치 켬: {joy_mode_topic} 가 AUTONOMOUS일 때만 주행 (그 외·신호 끊김 {self.joy_timeout} s → 정지)')
        else:
            self.get_logger().warn('조이스틱 안전장치 꺼짐 (require_joystick: false). 시뮬레이션 전용으로만 쓰세요')

    def on_scan(self, msg):
        self.scan, self.scan_t = (list(msg.ranges), msg.angle_min, msg.angle_increment), time.monotonic()

    def on_joy_mode(self, msg):
        self.joy_mode, self.joy_mode_t = str(msg.data).lower(), time.monotonic()

    def on_request(self, msg):
        self.request, self.request_t = str(msg.data), time.monotonic()

    def on_passable(self, msg):
        self.passable, self.passable_t = bool(msg.data), time.monotonic()

    def on_recovery_pose(self, msg):
        pose = msg.pose.pose
        q = pose.orientation
        heading = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.logic.update_recovery_pose(time.monotonic(), pose.position.x, pose.position.y, heading)

    def on_speed_limit(self, msg):
        self.speed_limit, self.speed_limit_t = max(0.0, float(msg.data)), time.monotonic()

    def on_duct(self, msg):
        self.duct, self.duct_t = (msg.drive.speed, msg.drive.steering_angle), time.monotonic()

    def on_lane(self, msg):
        self.lane, self.lane_t = (msg.drive.speed, msg.drive.steering_angle), time.monotonic()

    def on_lane_ok(self, msg):
        self.logic.on_lane_ok(time.monotonic(), msg.data)

    def on_pose_reset(self, msg):
        self.repeat, self.repeat_t = None, -1e9
        self.logic.reset_repeat_authorization()

    def on_repeat(self, msg):
        self.repeat, self.repeat_t = (msg.drive.speed, msg.drive.steering_angle), time.monotonic()

    def on_repeat_active(self, msg):
        self.logic.on_repeat_active(time.monotonic(), msg.data)

    def step(self):
        now = time.monotonic()
        scan = self.scan if now - self.scan_t < self.scan_timeout else None
        duct = self.duct if now - self.duct_t < self.p.cmd_timeout else None
        lane = self.lane if now - self.lane_t < self.p.cmd_timeout else None
        repeat = self.repeat if now - self.repeat_t < self.p.cmd_timeout else None
        limit = None
        if self.require_speed_limit:
            limit = self.speed_limit if scan is not None and now - self.speed_limit_t < self.p.cmd_timeout else 0.0
        armed = True
        if self.require_joystick:
            age = now - self.joy_mode_t
            armed = joystick_armed(self.joy_mode, age, self.joy_timeout)
            # 허용되지 않으면 logic이 즉시 정지시킨다. 다시 허용되면 0부터 accel로 가속
            if armed != self.last_armed:
                why = ('조이스틱 신호 없음' if age >= self.joy_timeout else f'조이스틱 {str(self.joy_mode).upper()}')
                if armed:
                    self.get_logger().info('▶ 자율주행 허용 (조이스틱 AUTONOMOUS)')
                else:
                    self.get_logger().warn(f'■ 자율주행 정지: {why}')
                self.last_armed = armed
        if self.p.use_request:
            request = self.request if now - self.request_t < self.p.request_timeout else None
            passable = self.passable and now - self.passable_t < self.p.passable_timeout
            v, s, mode, switched = self.logic.step_request(now, scan, duct, repeat, limit, request, passable,
                                                           armed=armed)
        else:
            v, s, mode, switched = self.logic.step(now, scan, duct, lane, repeat, limit, armed=armed)
        if self.logic.notice:
            self.get_logger().warn(f'{self.logic.notice}  ({now - self.t0:.1f}초)')
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.drive.speed = float(v)
        out.drive.steering_angle = float(s)
        self.pub.publish(out)
        self.mode_pub.publish(String(data=mode))
        source = self.logic.source if armed else 'joy_hold'
        self.source_pub.publish(String(data=source))
        self.publish_controller_status(out, source)
        if source != self.last_source:
            if self.last_source is not None:
                self.get_logger().info(f'명령 출처: {self.last_source} → {source}  ({now - self.t0:.1f}초)')
            self.last_source = source
        if switched:
            self.get_logger().info(f'🔀 {switched}  ({now - self.t0:.1f}초)')
        self.count += 1
        if self.count % int(self.p.rate_hz * 5) == 0:
            self.get_logger().info(f'[{mode}/{source}] {v:4.2f} m/s {s:+5.2f} rad')

    def publish_controller_status(self, drive, source):
        label, rgb = CONTROLLER_LABELS[source]
        marker = Marker()
        marker.header = drive.header
        marker.ns = 'controller_status'
        marker.type = Marker.TEXT_VIEW_FACING
        marker.action = Marker.ADD
        marker.frame_locked = True
        marker.lifetime.nanosec = 400_000_000
        marker.pose.position.x = 0.50
        marker.pose.position.z = 0.45
        marker.pose.orientation.w = 1.0
        marker.scale.z = 0.25
        marker.color.r, marker.color.g, marker.color.b = rgb
        marker.color.a = 1.0
        marker.text = f'{label} | cmd {drive.drive.speed:.2f} m/s'
        self.status_pub.publish(marker)


def main():
    rclpy.init()
    node = ModeManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            stop = AckermannDriveStamped()
            stop.header.frame_id = 'base_link'
            node.pub.publish(stop)          # 끌 때 정지 명령 한 번
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
