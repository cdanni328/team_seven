"""bev_view: 카메라 영상을 bev_homography.yaml로 펼친 위에서 본 영상(BEV)을 발행한다.

homography가 맞는지 눈으로 확인하는 도구다. 바닥의 직선 테이프가 BEV에서 곧고 평행하게,
격자 간격(0.5 m)과 실제 거리가 맞게 보이면 보정이 된 것이다. image_topic, process_width,
homography_file 기본값은 lane_perception.yaml과 같다(바꿨다면 -p 로 같이 넘긴다).

  ros2 run lane_perception bev_view
  ros2 run lane_perception bev_view --ros-args -p x_max:=2.5 -p y_max:=1.0 -p resolution:=0.005

발행: /lane/bev_image (RViz용 원본), /lane/bev_image/compressed (위가 차 앞쪽 = +x, 왼쪽이 차 왼쪽 = +y)
  RViz Image 디스플레이(lane_check.rviz의 'BEV (camera)')나 rqt_image_view로 본다.
"""

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from lane_perception.geometry import Undistorter, load_homography
from lane_perception.node import resolve_share_path


class BevView(Node):
    def __init__(self):
        super().__init__('bev_view')
        dp = self.declare_parameter
        topic = dp('image_topic', '/camera/image_raw').value
        info_topic = dp('camera_info_topic', '/camera/camera_info').value
        self.process_width = int(dp('process_width', 640).value)
        hfile = resolve_share_path(str(dp('homography_file', 'config/bev_homography.yaml').value))
        self.x_min = float(dp('x_min', 0.0).value)
        self.x_max = float(dp('x_max', 3.0).value)
        self.y_max = float(dp('y_max', 1.5).value)
        self.res = float(dp('resolution', 0.01).value)        # BEV 1 px = res [m]
        self.rate = float(dp('rate_hz', 5.0).value)
        self.hom = load_homography(hfile)
        if not self.hom.calibrated:
            self.get_logger().warn(f'{hfile} 는 캘리브레이션 전 예시 값입니다. BEV 거리는 실제와 다릅니다')
        if self.hom.width != self.process_width:
            self.get_logger().error(
                f'homography 해상도 {self.hom.width}x{self.hom.height} 와 process_width {self.process_width} 가 다릅니다')

        self.W = int(round(2 * self.y_max / self.res))
        self.H = int(round((self.x_max - self.x_min) / self.res))
        # BEV 픽셀 (col, row) -> 바닥 (x, y): x = x_max - res*row, y = y_max - res*col
        A = np.array([[0.0, -self.res, self.x_max], [-self.res, 0.0, self.y_max], [0.0, 0.0, 1.0]])
        self.M = self.hom.H_inv @ A                          # BEV 픽셀 -> 처리 해상도 영상 픽셀
        cols, rows = np.meshgrid(np.arange(self.W), np.arange(self.H))
        w = self.M[2, 0] * cols + self.M[2, 1] * rows + self.M[2, 2]
        if np.mean(w) < 0:                                   # 동차좌표 부호 통일 (카메라 앞 바닥이 양수)
            self.M = -self.M
            w = -w
        self.behind = w <= 1e-9                              # 지평선 너머: 영상에 대응점 없음
        self.overlay = self.make_grid()
        self.last = 0.0
        self.pub = self.create_publisher(CompressedImage, '/lane/bev_image/compressed', QoSProfile(depth=1))
        # RViz(Humble) Image 디스플레이용 원본. 구독자가 있을 때만 발행.
        self.pub_raw = self.create_publisher(Image, '/lane/bev_image', QoSProfile(depth=1))
        self.create_subscription(Image, topic, self.on_image, QoSProfile(depth=1))
        self.und = None
        if self.hom.rectified:          # H가 왜곡 보정 픽셀 기준이면 영상도 먼저 보정한다
            self.create_subscription(CameraInfo, info_topic, self.on_info, QoSProfile(depth=1))
        self.get_logger().info(
            f'bev_view: {topic} -> /lane/bev_image/compressed, x {self.x_min}~{self.x_max} m, '
            f'|y| <= {self.y_max} m, {self.res * 100:.1f} cm/px ({self.W}x{self.H})')

    def on_info(self, msg):
        if self.und is None and msg.width > 0 and abs(msg.k[0]) > 1e-9:
            self.und = Undistorter(msg.k, msg.d, msg.p, msg.width, msg.height, self.process_width,
                                   msg.distortion_model)
            self.get_logger().info('camera_info 받음: 왜곡 보정 후 BEV로 펼칩니다')

    def to_px(self, x, y):
        return int(round((self.y_max - y) / self.res)), int(round((self.x_max - x) / self.res))

    def make_grid(self):
        g = np.zeros((self.H, self.W, 3), np.uint8)
        step = 0.5
        for x in np.arange(np.ceil(self.x_min / step) * step, self.x_max + 1e-6, step):
            _, r = self.to_px(x, 0)
            cv2.line(g, (0, r), (self.W - 1, r), (0, 200, 0), 1)
            cv2.putText(g, f'{x:.1f}m', (3, max(r - 3, 10)), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
        for y in np.arange(-np.floor(self.y_max / step) * step, self.y_max + 1e-6, step):
            c, _ = self.to_px(0, y)
            cv2.line(g, (c, 0), (c, self.H - 1), (0, 200, 0) if abs(y) > 1e-6 else (0, 255, 255), 1)
        return g

    def on_image(self, msg):
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.rate > 0 and now - self.last < 1.0 / self.rate:
            return
        self.last = now
        if msg.encoding not in ('bgr8', 'rgb8'):
            self.get_logger().warn(f'지원하지 않는 인코딩 {msg.encoding} (bgr8/rgb8만)', throttle_duration_sec=5.0)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        img = img.reshape(msg.height, msg.width, 3)
        if msg.encoding == 'rgb8':
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        ph = int(round(msg.height * self.process_width / float(msg.width)))
        img = cv2.resize(img, (self.process_width, ph), interpolation=cv2.INTER_AREA)
        if self.hom.rectified:
            if self.und is None:
                self.get_logger().warn('camera_info를 기다리는 중 (왜곡 보정용)', throttle_duration_sec=5.0)
                return
            img = self.und.rectify_image(img)
        bev = cv2.warpPerspective(img, self.M, (self.W, self.H),
                                  flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderValue=(40, 40, 40))
        bev[self.behind] = (40, 40, 40)
        m = self.overlay.any(axis=2)
        bev[m] = (0.4 * bev[m] + 0.6 * self.overlay[m]).astype(np.uint8)
        if self.pub_raw.get_subscription_count() > 0:
            raw = Image(header=msg.header, height=self.H, width=self.W, encoding='bgr8',
                        is_bigendian=0, step=self.W * 3, data=bev.tobytes())
            raw.header.frame_id = 'base_link'
            self.pub_raw.publish(raw)
        ok, buf = cv2.imencode('.jpg', bev, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
        if ok:
            out = CompressedImage(header=msg.header, format='jpeg', data=buf.tobytes())
            out.header.frame_id = 'base_link'
            self.pub.publish(out)


def main():
    rclpy.init()
    node = BevView()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
