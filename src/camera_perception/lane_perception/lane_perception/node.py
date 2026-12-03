"""lane_perception: /camera/image_raw → /lane/center_path, /lane/left_path, /lane/right_path (+ 디버그 이미지)

모든 Path는 frame base_link (x 앞, y 왼쪽), 점은 차에서 가까운 순, header.stamp는 이미지 stamp.
homography가 rectified: true면 camera_info(K, D)로 마스크 픽셀의 렌즈 왜곡을 보정한 뒤 바닥으로 바꾼다.
차선을 못 찾으면 빈 Path를 발행한다 (lane_follower가 '놓침'으로 처리).
"""
import os
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Header

from lane_perception.geometry import Undistorter, ground_to_pixels, load_homography, pixels_to_ground
from lane_perception.lanes import LaneDetector, LaneParams
from lane_perception.masks import make_backend


def to_path(points, header):
    msg = Path()
    msg.header = header
    for x, y in points:
        ps = PoseStamped()
        ps.header = header
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.orientation.w = 1.0
        msg.poses.append(ps)
    return msg


def resolve_share_path(path):
    if os.path.isabs(path):
        return path
    return os.path.join(get_package_share_directory('lane_perception'), path)


class LanePerception(Node):
    def __init__(self):
        super().__init__('lane_perception')
        dp = self.declare_parameter
        image_topic = dp('image_topic', '/camera/image_raw').value
        camera_info_topic = dp('camera_info_topic', '/camera/camera_info').value
        backend_name = str(dp('mask_backend', 'hsv').value)
        self.process_width = int(dp('process_width', 640).value)
        self.roi_top_ratio = float(dp('roi_top_ratio', 0.45).value)
        hsv = {k: int(dp(k, v).value) for k, v in
               (('h_min', 18), ('h_max', 35), ('s_min', 80), ('s_max', 255), ('v_min', 80), ('v_max', 255))}
        yolo = {'model': str(dp('yolo_model', '~/lane_yolo/lane_v2_fp16.engine').value),
                'conf': float(dp('yolo_conf', 0.25).value),
                'iou': float(dp('yolo_iou', 0.5).value),
                'imgsz': int(dp('yolo_imgsz', 480).value)}
        homography_file = str(dp('homography_file', 'config/bev_homography.yaml').value)
        self.stride = max(1, int(dp('pixel_stride', 2).value))
        lp = LaneParams(
            x_min=float(dp('x_min', 0.3).value),
            x_max=float(dp('x_max', 3.0).value),
            y_max=float(dp('y_max', 1.5).value),
            min_blob_points=int(dp('min_blob_points', 30).value),
            min_elongation=float(dp('min_elongation', 3.0).value),
            lane_width=float(dp('lane_width', 0.8).value),
            x_start=float(dp('x_start', 0.3).value),
            ds=float(dp('ds', 0.1).value),
        )
        self.debug_period = 0.0
        rate = float(dp('debug_rate_hz', 5.0).value)
        if rate > 0.0:
            self.debug_period = 1.0 / rate

        try:
            self.backend = make_backend(backend_name, yolo=yolo, **hsv)
        except (NotImplementedError, FileNotFoundError) as e:
            self.get_logger().error(str(e))
            raise
        self.det = LaneDetector(lp)
        self.bridge = CvBridge()

        self.und = None              # rectified homography일 때 camera_info로 만든다
        self.info_key = None
        self.hom = None
        path = resolve_share_path(homography_file)
        try:
            self.hom = load_homography(path)
        except Exception as e:  # noqa: BLE001 - 파일이 없거나 형식이 틀림
            self.get_logger().error(f'homography 파일을 읽지 못함 ({path}): {e}. 차선을 발행하지 않습니다(빈 Path)')
        if self.hom is not None:
            if not self.hom.calibrated:
                self.get_logger().warn(
                    f'{path} 는 캘리브레이션 전 예시 값입니다. 카메라 고정 후 bev_calibrator로 다시 만드세요')
            if self.hom.width != self.process_width:
                self.get_logger().error(
                    f'homography 해상도 {self.hom.width}x{self.hom.height} 와 process_width {self.process_width} 가 다릅니다')
            elif not self.hom.rectified:
                self.log_roi_reach()
            if self.hom.calibrated and not self.hom.rectified:
                self.get_logger().warn(
                    'homography가 왜곡 보정 없이(rectified: false) 만들어졌습니다. 렌즈 왜곡 때문에 보정점 밖은 '
                    '수 cm 이상 틀어질 수 있습니다. camera_info를 연결한 뒤 bev_calibrator를 다시 실행하세요')

        self.pub_center = self.create_publisher(Path, '/lane/center_path', 10)
        self.pub_left = self.create_publisher(Path, '/lane/left_path', 10)
        self.pub_right = self.create_publisher(Path, '/lane/right_path', 10)
        self.pub_debug = self.create_publisher(CompressedImage, '/lane/debug_image/compressed', QoSProfile(depth=1))
        # RViz(Humble) Image 디스플레이는 CompressedImage를 못 받으므로 원본도 낸다. 구독자가 있을 때만 발행.
        self.pub_debug_raw = self.create_publisher(Image, '/lane/debug_image', QoSProfile(depth=1))
        # 영상은 reliable로 받는다: 1280x720 BGR8은 한 장 2.7 MB라 UDP 조각으로 나뉘는데, best effort면
        # 조각 하나만 잃어도 한 장 전체가 버려진다(실측: best effort 23 Hz / reliable 30 Hz).
        # spinnaker 드라이버는 image_transport 기본 QoS(reliable)로 발행하므로 연결된다.
        # depth 1: 처리가 밀리면 오래된 영상은 버리고 최신 영상만 처리.
        self.create_subscription(Image, image_topic, self.on_image, QoSProfile(depth=1))
        if self.hom is not None and self.hom.rectified:
            self.create_subscription(CameraInfo, camera_info_topic, self.on_camera_info, QoSProfile(depth=1))
            self.get_logger().info(f'왜곡 보정 사용: {camera_info_topic} 의 K, D로 마스크 픽셀을 보정합니다')

        self.last_debug = 0.0
        self.stat_t0 = time.monotonic()
        self.stat_ms = []
        self.stat_found = 0
        self.get_logger().info(
            f'lane_perception 시작: 입력 {image_topic}, 마스크 {backend_name}, 처리 폭 {self.process_width}px, '
            f'차선 폭 {lp.lane_width} m')

    def on_camera_info(self, msg):
        key = (msg.width, msg.height, tuple(msg.k), tuple(msg.d), tuple(msg.p), msg.distortion_model)
        if key == self.info_key:
            return
        if msg.width == 0 or abs(msg.k[0]) < 1e-9:
            self.get_logger().error('camera_info가 캘리브레이션되지 않았습니다 (K가 0). 차선을 발행하지 않습니다',
                                    throttle_duration_sec=5.0)
            return
        try:
            und = Undistorter(msg.k, msg.d, msg.p, msg.width, msg.height, self.process_width,
                              msg.distortion_model)
        except ValueError as e:
            self.get_logger().error(str(e), throttle_duration_sec=5.0)
            return
        if (und.width, und.height) != (self.hom.width, self.hom.height):
            self.get_logger().error(
                f'camera_info {msg.width}x{msg.height} 를 처리 폭으로 줄인 {und.width}x{und.height} 가 '
                f'homography {self.hom.width}x{self.hom.height} 와 다릅니다', throttle_duration_sec=5.0)
            return
        self.und, self.info_key = und, key
        self.get_logger().info(f'camera_info 적용: {msg.width}x{msg.height}, 모델 {msg.distortion_model}')
        self.log_roi_reach()

    def log_roi_reach(self):
        h = self.hom
        top = int(h.height * self.roi_top_ratio)
        uv = np.array([[h.width / 2.0, top]])
        if self.und is not None:
            uv = self.und.raw_to_rect(uv)
        g, ok = pixels_to_ground(h, uv)
        if ok[0] and 0.0 < g[0, 0] < 50.0:
            self.get_logger().info(f'ROI 위쪽 경계 = 정면 {g[0, 0]:.2f} m (x_max {self.det.p.x_max} m까지 보려면 roi_top_ratio 조정)')
        else:
            self.get_logger().info('ROI 위쪽 경계가 지평선 위입니다 (하늘 영역 포함, 바닥 점만 사용)')

    def publish_all(self, header, res=None):
        empty = np.zeros((0, 2))
        self.pub_center.publish(to_path(res.center if res else empty, header))
        self.pub_left.publish(to_path(res.left_pts if res else empty, header))
        self.pub_right.publish(to_path(res.right_pts if res else empty, header))

    def on_image(self, msg):
        t0 = time.perf_counter()
        header = Header(stamp=msg.header.stamp, frame_id='base_link')
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'이미지 변환 실패: {e}', throttle_duration_sec=5.0)
            return
        h0, w0 = img.shape[:2]
        pw = self.process_width
        ph = int(round(h0 * pw / float(w0)))
        if (w0, h0) != (pw, ph):
            img = cv2.resize(img, (pw, ph), interpolation=cv2.INTER_AREA)
        if self.hom is None or (pw, ph) != (self.hom.width, self.hom.height):
            if self.hom is not None:
                self.get_logger().error(
                    f'처리 해상도 {pw}x{ph} 가 homography {self.hom.width}x{self.hom.height} 와 다릅니다. '
                    'bev_calibrator를 같은 process_width로 다시 실행하세요', throttle_duration_sec=5.0)
            self.publish_all(header)
            return
        if self.hom.rectified and self.und is None:
            self.get_logger().warn('camera_info를 기다리는 중 (왜곡 보정용). 차선을 발행하지 않습니다',
                                   throttle_duration_sec=5.0)
            self.publish_all(header)
            return

        roi_top = min(max(int(ph * self.roi_top_ratio), 0), ph - 1)
        mask = self.backend(img[roi_top:])
        s = self.stride
        rows, cols = np.nonzero(mask[::s, ::s])
        if self.und is not None:
            uv = self.und.lut[rows * s + roi_top, cols * s]       # 원본 → 왜곡 보정 픽셀 (미리 계산한 표)
        else:
            uv = np.stack([cols * s, rows * s + roi_top], axis=1).astype(float)
        ground, ok = pixels_to_ground(self.hom, uv)
        ground = ground[ok]

        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if now <= 0.0:
            now = self.get_clock().now().nanoseconds * 1e-9
        res = self.det.process(ground, now)
        self.publish_all(header, res)

        ms = (time.perf_counter() - t0) * 1000.0
        self.stat_ms.append(ms)
        if len(res.center) > 0:
            self.stat_found += 1
        if self.debug_period > 0.0 and time.monotonic() - self.last_debug >= self.debug_period:
            self.last_debug = time.monotonic()
            self.publish_debug(msg.header, img, mask, roi_top, res, ms)
        if time.monotonic() - self.stat_t0 >= 5.0:
            n = len(self.stat_ms)
            self.get_logger().info(
                f'⏱ 처리 평균 {np.mean(self.stat_ms):.1f} ms, 최대 {np.max(self.stat_ms):.1f} ms '
                f'(카메라 30 fps 한도 33 ms) | 중심선 발행 {self.stat_found}/{n} 프레임')
            self.stat_t0, self.stat_ms, self.stat_found = time.monotonic(), [], 0

    def publish_debug(self, src_header, img, mask, roi_top, res, ms):
        vis = img.copy()
        roi = vis[roi_top:]
        sel = mask > 0
        roi[sel] = (0.5 * roi[sel] + 0.5 * np.array([255, 0, 255])).astype(np.uint8)
        cv2.line(vis, (0, roi_top), (vis.shape[1] - 1, roi_top), (200, 200, 200), 1)
        for pts, color in ((res.left_pts, (255, 128, 0)), (res.right_pts, (0, 0, 255)), (res.center, (0, 255, 0))):
            if len(pts) < 2:
                continue
            uv, ok = ground_to_pixels(self.hom, pts)
            uv = uv[ok]
            if self.und is not None and len(uv):
                uv = self.und.rect_to_raw(uv)                    # 보정 픽셀 → 원본 영상 위에 그리기
            if len(uv) >= 2 and np.all(np.isfinite(uv)):
                cv2.polylines(vis, [np.round(uv).astype(np.int32).reshape(-1, 1, 2)], False, color, 2)
        text = (f"L:{'O' if res.left is not None else 'X'} R:{'O' if res.right is not None else 'X'} "
                f'pts:{res.n_points} {ms:.0f}ms')
        cv2.putText(vis, text, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 3)
        cv2.putText(vis, text, (5, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        ok, buf = cv2.imencode('.jpg', vis, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
        if not ok:
            return
        out = CompressedImage()
        out.header = src_header
        out.format = 'jpeg'
        out.data = buf.tobytes()
        self.pub_debug.publish(out)
        if self.pub_debug_raw.get_subscription_count() > 0:
            raw = self.bridge.cv2_to_imgmsg(vis, encoding='bgr8')
            raw.header = src_header
            self.pub_debug_raw.publish(raw)


def main():
    rclpy.init()
    node = None
    try:
        node = LanePerception()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
