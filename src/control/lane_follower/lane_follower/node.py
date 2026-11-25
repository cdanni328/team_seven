"""lane_follower: /lane/center_path (nav_msgs/Path, base_link 기준) → /lane/drive, /lane/ok
/drive(mode_manager 최종 출력)를 구독해서 현재 속도와 지연 보상용 명령 기록을 얻는다."""
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Path
from rclpy.node import Node
from std_msgs.msg import Bool

from lane_follower.logic import LaneLogic, Params, sample_path


class LaneFollower(Node):
    def __init__(self):
        super().__init__('lane_follower')
        defaults = Params()
        names = ['v_max', 'v_min', 'a_lat', 'q_l1', 'm_l1', 'l1_min', 'l1_max', 'wheelbase', 'max_steer',
                 'max_dist', 'jump', 'hold', 'min_path', 'predict_t', 'rate_hz']
        kw = {n: float(self.declare_parameter(n, float(getattr(defaults, n))).value) for n in names}
        kw['distances'] = list(self.declare_parameter('distances', defaults.distances).value)
        self.p = Params(**kw)
        self.timeout = float(self.declare_parameter('path_timeout', 0.25).value)
        path_topic = self.declare_parameter('path_topic', '/lane/center_path').value
        fb_topic = self.declare_parameter('drive_feedback_topic', '/drive').value
        out_topic = self.declare_parameter('out_topic', '/lane/drive').value

        self.logic = LaneLogic(self.p)
        self.path, self.path_t = None, -1e9
        self.warned_frame = False
        self.create_subscription(Path, path_topic, self.on_path, 10)
        self.create_subscription(AckermannDriveStamped, fb_topic, self.on_drive, 10)
        self.pub = self.create_publisher(AckermannDriveStamped, out_topic, 10)
        self.ok_pub = self.create_publisher(Bool, '/lane/ok', 10)
        self.create_timer(1.0 / self.p.rate_hz, self.step)
        self.count = 0
        self.get_logger().info(f'lane_follower 시작: 최고 {self.p.v_max} m/s, 지연보상 {self.p.predict_t} s, 입력 {path_topic}')

    def on_path(self, msg):
        if msg.header.frame_id not in ('base_link', '') and not self.warned_frame:
            self.get_logger().warn(f'중심선 frame이 {msg.header.frame_id} 입니다. base_link 기준(x 앞, y 왼쪽)이어야 합니다')
            self.warned_frame = True
        pts = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.path = sample_path(pts, self.p.distances)
        self.path_t = time.monotonic()

    def on_drive(self, msg):
        self.logic.on_drive(time.monotonic(), msg.drive.speed, msg.drive.steering_angle)

    def step(self):
        now = time.monotonic()
        pts = self.path if now - self.path_t < self.timeout else None
        v, s, ok = self.logic.step(now, pts)
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'base_link'
        out.drive.speed = float(v)
        out.drive.steering_angle = float(s)
        self.pub.publish(out)
        self.ok_pub.publish(Bool(data=ok))
        self.count += 1
        if self.count % int(self.p.rate_hz * 5) == 0:
            self.get_logger().info(
                f'명령 {v:4.2f} m/s {s:+5.2f} rad | 차선 {"정상" if ok else "놓침"} | '
                f'버린 점 {self.logic.rejects}회, 놓침 유지 {self.logic.hold_s:.1f}초')


def main():
    rclpy.init()
    node = LaneFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
