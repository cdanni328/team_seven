"""lane_scan_fusion: /scan + /lane/left_path, /lane/right_path → /scan_fused (구현명세서 6.3)

/scan_fused는 slam_toolbox 전용이다. duct_follower, mode_manager, lap_planner는 원래 /scan을 쓴다.
출력은 입력 스캔과 header·각도·점 개수가 같고, 가상 차선 점이 들어간 빔만 거리(더 가까운 값)와 intensity(0)가 바뀐다.
"""
import time

import numpy as np
import rclpy
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from lane_scan_fusion.fusion import LaneMemory, fuse_scan, quat_to_rot, transform_xy


def stamp_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def tf_to_rt(tf):
    q = tf.transform.rotation
    t = tf.transform.translation
    return quat_to_rot(q.x, q.y, q.z, q.w), np.array([t.x, t.y, t.z])


class LaneScanFusion(Node):
    def __init__(self):
        super().__init__('lane_scan_fusion')
        dp = self.declare_parameter
        scan_topic = dp('scan_topic', '/scan').value
        left_topic = dp('left_topic', '/lane/left_path').value
        right_topic = dp('right_topic', '/lane/right_path').value
        out_topic = dp('out_topic', '/scan_fused').value
        self.odom_frame = dp('odom_frame', 'odom').value
        self.grid = float(dp('grid', 0.05).value)
        self.use_lane = bool(dp('use_lane', True).value)
        self.tf_timeout = Duration(seconds=float(dp('tf_timeout', 0.05).value))
        self.memory = LaneMemory(self.grid, float(dp('memory_radius', 4.0).value),
                                 float(dp('memory_age', 5.0).value))

        self.tf_buffer = Buffer()
        # TF 구독은 TransformListener가 Reentrant 콜백 그룹으로 만든다. main()에서 MultiThreadedExecutor로
        # 돌리므로, 스캔·차선 콜백이 TF를 기다리는 동안에도 TF가 수신된다. (스캔·차선 콜백끼리는 기본
        # 그룹이라 동시에 실행되지 않아 기억(dict)을 잠그지 않아도 된다.)
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Path, left_topic, self.on_path, 10)
        self.create_subscription(Path, right_topic, self.on_path, 10)
        # reliable 발행: best effort 구독자(slam_toolbox)와 reliable 구독자(RViz 기본) 모두 연결된다
        self.pub = self.create_publisher(LaserScan, out_topic, QoSProfile(depth=5))

        self.stat_t0 = time.monotonic()
        self.stat = {'scans': 0, 'fused': 0, 'beams': 0, 'tf_fail': 0, 'ms': []}
        self.get_logger().info(
            f'lane_scan_fusion 시작: {scan_topic} + 차선 → {out_topic}, 기억 반경 {self.memory.radius} m / '
            f'{self.memory.max_age} s, 차선 사용 {"켬" if self.use_lane else "끔"}')

    def on_path(self, msg):
        if not self.use_lane or not msg.poses:
            return
        try:
            tf = self.tf_buffer.lookup_transform(
                self.odom_frame, msg.header.frame_id, Time.from_msg(msg.header.stamp), self.tf_timeout)
        except TransformException as e:
            self.stat['tf_fail'] += 1
            self.get_logger().warn(f'차선 TF 실패 ({self.odom_frame} ← {msg.header.frame_id}): {e}',
                                   throttle_duration_sec=5.0)
            return
        R, t = tf_to_rt(tf)
        pts = np.array([(p.pose.position.x, p.pose.position.y) for p in msg.poses], dtype=float)
        self.memory.add(transform_xy(pts, R, t), stamp_sec(msg.header.stamp))

    def on_scan(self, msg):
        if not self.use_lane:
            self.pub.publish(msg)
            return
        t0 = time.perf_counter()
        try:
            tf = self.tf_buffer.lookup_transform(
                msg.header.frame_id, self.odom_frame, Time.from_msg(msg.header.stamp), self.tf_timeout)
        except TransformException as e:
            self.stat['tf_fail'] += 1
            self.get_logger().warn(f'스캔 TF 실패 ({msg.header.frame_id} ← {self.odom_frame}): {e}. 원래 스캔 그대로 발행',
                                   throttle_duration_sec=5.0)
            self.pub.publish(msg)
            return
        R, t = tf_to_rt(tf)                  # odom 점 → laser 점
        laser_in_odom = -R.T @ t             # laser 원점의 odom 좌표 (기억 정리 기준)
        self.memory.prune(laser_in_odom[:2], stamp_sec(msg.header.stamp))
        pts_laser = transform_xy(self.memory.points(), R, t)
        fused, replaced = fuse_scan(msg.ranges, msg.angle_min, msg.angle_increment,
                                    msg.range_min, msg.range_max, pts_laser, self.grid)
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_max = msg.angle_max
        out.angle_increment = msg.angle_increment
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min = msg.range_min
        out.range_max = msg.range_max
        out.ranges = fused.tolist()
        if len(msg.intensities) == len(fused):
            inten = np.asarray(msg.intensities, dtype=np.float32)
            inten[replaced] = 0.0
            out.intensities = inten.tolist()
        else:
            out.intensities = list(msg.intensities)
        self.pub.publish(out)

        s = self.stat
        s['scans'] += 1
        n_rep = int(np.count_nonzero(replaced))
        if n_rep:
            s['fused'] += 1
            s['beams'] += n_rep
        s['ms'].append((time.perf_counter() - t0) * 1000.0)
        if time.monotonic() - self.stat_t0 >= 10.0:
            self.get_logger().info(
                f'스캔 {s["scans"]}개 중 차선 합친 스캔 {s["fused"]}개 (평균 {s["beams"] / max(1, s["fused"]):.0f}빔), '
                f'기억 점 {len(self.memory)}개, TF 실패 {s["tf_fail"]}회, 처리 평균 {np.mean(s["ms"]):.1f} ms')
            self.stat_t0 = time.monotonic()
            self.stat = {'scans': 0, 'fused': 0, 'beams': 0, 'tf_fail': 0, 'ms': []}


def main():
    rclpy.init()
    node = LaneScanFusion()
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
