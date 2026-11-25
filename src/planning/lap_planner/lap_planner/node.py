"""lap_planner: 1바퀴 학습 → 2·3바퀴 반복 (구현명세서 7.2)

입력: TF map → base_link (slam_toolbox), /odom (속도), /drive (조향, 지연 보상용), /mode, /map, /scan (장애물 감시)
출력: /lap_planner/path, /lap_planner/recorded_path, /lap_planner/state, /lap,
      /repeat/drive, /repeat/active, /race/done
/drive는 발행하지 않는다 (mode_manager만 발행). 차는 어느 상태에서도 lap_planner 때문에 멈추지 않는다.
"""
import datetime
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Int32, String
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from lap_planner.build import BuildError, BuildParams, build_repeat_path
from lap_planner.corridor import GridMap
from lap_planner.fsm import BUILD, DONE, REPEAT, WAIT_START, LapFSM
from lap_planner.recorder import LapRecorder
from lap_planner.reference import lap_from_graph
from lap_planner.tracker import PathTracker, TrackerParams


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
        total_laps = int(dp('total_laps', 3).value)
        self.map_frame = str(dp('map_frame', 'map').value)
        self.base_frame = str(dp('base_frame', 'base_link').value)
        scan_topic = str(dp('scan_topic', '/scan').value)
        graph_topic = str(dp('graph_topic', '/slam_toolbox/graph_visualization').value)
        self.use_graph = bool(dp('use_graph', True).value)
        self.debug_dir = os.path.expanduser(str(dp('debug_dir', '~/.ros/lap_planner').value))
        self.rate_hz = f('rate_hz', 40.0)
        self.map_wait = f('map_wait', 2.5)
        # 3바퀴를 센 뒤 이만큼 더 달린 다음 /race/done. 지도 좌표 출발선은 SLAM 오차만큼 실제 출발선과
        # 어긋나므로(시뮬레이션에서 0.3 m), 결승선을 확실히 넘은 뒤 멈추게 한다.
        self.done_extra = f('done_extra_distance', 1.5)
        self.done_dist0 = None
        self.race_done = False
        self.recorder = LapRecorder(f('record_ds', 0.05), f('min_lap_length', 15.0), f('gate_half_width', 1.0))
        self.fsm = LapFSM(self.enable_repeat, total_laps, f('start_speed', 0.3))
        self.bp = BuildParams(
            seam_len=f('seam_len', 1.5), opt_ds=f('opt_ds', 0.2),
            car_half_width=f('car_half_width', 0.15), safety_margin=f('safety_margin', 0.10),
            max_corridor=f('max_corridor', 1.5), w_dev=f('w_dev', 0.001), opt_timeout=f('opt_timeout', 3.0),
            v_cap=f('v_cap', 1.5), a_lat=f('a_lat', 3.0), a_acc=f('a_acc', 2.0), a_dec=f('a_dec', 3.0),
            v_min_repeat=f('v_min_repeat', 0.8))
        self.tp = TrackerParams(
            wheelbase=f('wheelbase', 0.33), max_steer=f('max_steer', 0.4), predict_t=f('predict_t', 0.1),
            q_l1=f('q_l1', 0.5), m_l1=f('m_l1', 0.3), l1_min=f('l1_min', 0.5), l1_max=f('l1_max', 2.0),
            car_half_width=self.bp.car_half_width,
            tf_max_age=f('tf_max_age', 0.2), max_lateral=f('max_lateral', 0.30),
            max_heading_deg=f('max_heading_deg', 35.0), max_jump=f('max_jump', 0.30),
            reengage_time=f('reengage_time', 1.0), reengage_lateral=f('reengage_lateral', 0.15),
            obstacle_min_points=int(dp('obstacle_min_points', 3).value),
            obstacle_known_tol=f('obstacle_known_tol', 0.10))

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)   # Reentrant 그룹 (main의 MultiThreadedExecutor)

        self.speed = 0.0
        self.steer = 0.0
        self.mode = ''
        self.map_msg = None
        self.map_count = 0
        self.graph_nodes = None              # slam_toolbox 그래프 노드 (id 순서, 지도 좌표)
        self.scan_xy = None
        self.tracker = None
        self.build_req_t = None
        self.build_req_count = 0
        self.build_thread = None
        self.build_out = None                # (ok, result or reason)
        self.build_lock = threading.Lock()
        self.last_pose_xy = None

        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_drive, 20)
        self.create_subscription(String, '/mode', self.on_mode, 10)
        # /map은 volatile로 구독: 발행자가 transient local이든 volatile이든 연결된다 (지도는 1초마다 갱신)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, QoSProfile(depth=1))
        self.create_subscription(LaserScan, scan_topic, self.on_scan, qos_profile_sensor_data)
        self.create_subscription(MarkerArray, graph_topic, self.on_graph, 1)

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub_path = self.create_publisher(Path, '/lap_planner/path', latched)
        self.pub_rec = self.create_publisher(Path, '/lap_planner/recorded_path', QoSProfile(depth=1))
        self.pub_state = self.create_publisher(String, '/lap_planner/state', 10)
        self.pub_lap = self.create_publisher(Int32, '/lap', 10)
        self.pub_drive = self.create_publisher(AckermannDriveStamped, '/repeat/drive', 10)
        self.pub_active = self.create_publisher(Bool, '/repeat/active', 10)
        self.pub_done = self.create_publisher(Bool, '/race/done', 10)

        self.tick = 0
        self.t_last_slow = 0.0
        self.t_last_done = 0.0
        self.t_last_tfwarn = 0.0
        self.active_time = 0.0
        self.create_timer(1.0 / self.rate_hz, self.step)
        self.get_logger().info(
            f'lap_planner 시작: 반복 주행 {"켬" if self.enable_repeat else "끔"}, {total_laps}바퀴, '
            f'margin {self.bp.margin:.2f} m, v_cap {self.bp.v_cap} m/s')

    # ------------------------------------------------------------------ 입력
    def on_odom(self, msg):
        self.speed = float(msg.twist.twist.linear.x)

    def on_drive(self, msg):
        self.steer = float(msg.drive.steering_angle)

    def on_mode(self, msg):
        self.mode = msg.data

    def on_map(self, msg):
        self.map_msg = msg
        self.map_count += 1

    def on_graph(self, msg):
        """slam_toolbox 그래프 시각화: ns 'slam_toolbox' 구(SPHERE) = 보정된 노드 위치 (id = 추가 순서)."""
        nodes = [(m.id, m.pose.position.x, m.pose.position.y) for m in msg.markers
                 if m.ns == 'slam_toolbox' and m.type == Marker.SPHERE and m.action == Marker.ADD]
        if nodes:
            nodes.sort()
            self.graph_nodes = np.array([(x, y) for _, x, y in nodes], dtype=float)

    def on_scan(self, msg):
        if self.fsm.state != REPEAT:
            self.scan_xy = None
            return
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, msg.header.frame_id, Time())
        except TransformException:
            self.scan_xy = None
            return
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > max(msg.range_min, 0.01)) & (r < min(msg.range_max, 4.0))
        lx, ly = r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])
        q, t = tf.transform.rotation, tf.transform.translation
        # LiDAR가 뒤집혀 있으면(roll π) y가 반대: 3D 회전으로 정확히 변환
        R = _quat_to_rot(q.x, q.y, q.z, q.w)
        pts = np.stack([lx, ly, np.zeros_like(lx)], axis=1) @ R.T + np.array([t.x, t.y, t.z])
        self.scan_xy = pts[:, :2]

    def pose(self):
        """→ (x, y, yaw, TF 나이 [s]) 또는 None."""
        try:
            tf = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time())
        except TransformException as e:
            now = time.monotonic()
            if now - self.t_last_tfwarn > 5.0:
                self.t_last_tfwarn = now
                self.get_logger().warn(f'TF {self.map_frame} → {self.base_frame} 없음 (slam_toolbox 확인): {e}')
            return None
        age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds * 1e-9
        t = tf.transform.translation
        return t.x, t.y, yaw_of(tf.transform.rotation), max(0.0, age)

    # ------------------------------------------------------------------ 경로 생성 (별도 스레드)
    def start_build(self):
        lap_tf = self.recorder.lap_xy(1)
        p0 = self.recorder.p0.copy()
        map_msg = self.map_msg
        bp = self.bp
        # 기준선 출처: slam_toolbox 그래프(지도와 같은 보정된 위치)를 우선, 없으면 TF로 기록한 경로.
        # TF 기록은 loop closure 전 위치라, SLAM이 1바퀴 도중 잠깐 틀렸다면 최종 지도와 어긋난다.
        lap_graph = None
        if self.use_graph and self.graph_nodes is not None:
            lap_graph = lap_from_graph(self.graph_nodes, p0, self.recorder.min_lap_length)
        lap_xy, source = (lap_graph, 'graph') if lap_graph is not None else (lap_tf, 'tf')

        def work():
            res, err = None, ''
            try:
                if map_msg is None:
                    raise BuildError('지도(/map)를 한 번도 받지 못함')
                grid = GridMap.from_msg(map_msg)
                res = build_repeat_path(lap_xy, p0, grid, bp)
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
            f'경로 생성 시작: 기준선 출처 {source} ({len(lap_xy)}점, TF 기록 {len(lap_tf)}점, '
            f'그래프 노드 {0 if self.graph_nodes is None else len(self.graph_nodes)}개), 지도 {"있음" if map_msg else "없음"}')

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
                f'곡률 비용 {i["curv_ref"]:.4f} → {i["curv_opt"]:.4f}, 속도 {i["v_min"]:.2f}~{i["v_max"]:.2f} m/s')
            self.tracker = PathTracker(payload.path, payload.speeds, self.tp,
                                       known_clearance=payload.grid.clearance if payload.grid is not None else None)
            self.pub_path.publish(make_path(payload.path, self.map_frame, self.get_clock().now().to_msg()))
        else:
            self.get_logger().error(f'경로 생성 실패 → 반응형 주행 계속: {payload}')
        self.fsm.build_finished(ok)
        self.log_state()

    # ------------------------------------------------------------------ 주기 처리
    def log_state(self):
        self.get_logger().info(f'상태: {self.fsm.state} (완료 바퀴 {self.recorder.laps})')
        self.pub_state.publish(String(data=self.fsm.state))

    def publish_active(self, active):
        self.pub_active.publish(Bool(data=bool(active)))

    def step(self):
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
            elif st != WAIT_START and self.tick % 2 == 0:   # 20 Hz 기록 (DONE 뒤에도 초과 주행 거리 측정)
                if self.recorder.update(x, y, yaw, now, self.mode):
                    self.get_logger().info(
                        f'🏁 {self.recorder.laps}바퀴 완료 (누적 {self.recorder.total_dist:.1f} m)')
                    self.pub_lap.publish(Int32(data=self.recorder.laps))
                    if self.fsm.lap_completed(self.recorder.laps):
                        if self.fsm.state == BUILD:
                            self.build_req_t = now
                            self.build_req_count = self.map_count
                        if self.fsm.state == DONE:
                            self.done_dist0 = self.recorder.total_dist
                        self.log_state()

        st = self.fsm.state
        if st == BUILD:
            if self.build_thread is None:
                if self.map_count > self.build_req_count or now - self.build_req_t >= self.map_wait:
                    self.start_build()
            elif not self.build_thread.is_alive():
                self.finish_build()

        st = self.fsm.state
        if st == REPEAT and self.tracker is not None:
            if pose is None:
                self.publish_active(False)
            else:
                x, y, yaw, age = pose
                v, s, active, reason, changed = self.tracker.step(
                    now, x, y, yaw, self.speed, self.steer, age, self.scan_xy)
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
                        self.get_logger().warn(f'반복 주행 중단 → 반응형: {reason} (지도 위치 {x:.2f}, {y:.2f})')
        else:
            self.publish_active(False)

        if st == DONE and not self.race_done and self.done_dist0 is not None:
            if self.recorder.total_dist - self.done_dist0 >= self.done_extra:
                self.race_done = True
                self.get_logger().info(f'🏁 결승선 지나 {self.done_extra} m 더 주행 → /race/done')
        if self.race_done and now - self.t_last_done >= 0.5:
            self.t_last_done = now
            self.pub_done.publish(Bool(data=True))

        if now - self.t_last_slow >= 1.0:          # 1 Hz: 상태, 바퀴, 미리보기 경로, race/done=false
            self.t_last_slow = now
            self.pub_state.publish(String(data=st))
            self.pub_lap.publish(Int32(data=self.recorder.laps))
            if not self.race_done:
                self.pub_done.publish(Bool(data=False))
            if self.recorder.started and st not in (DONE,):
                self.pub_rec.publish(make_path(self.recorder.preview_xy(), self.map_frame, now_ros.to_msg()))
            if st == REPEAT and self.tracker is not None and self.tick % int(5 * self.rate_hz) < self.rate_hz:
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
