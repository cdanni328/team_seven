"""hsv_tuner: 카메라 영상(또는 bag 재생)을 보면서 trackbar로 HSV 범위를 조정한다.

  ros2 run lane_perception hsv_tuner
  ros2 run lane_perception hsv_tuner --ros-args -p image_topic:=/camera/image_raw -p roi_top_ratio:=0.45

창: 왼쪽 원본(ROI 경계선 표시), 오른쪽 마스크. 키: s = 현재 값 출력(yaml에 붙여넣기), q 또는 ESC = 종료.
GUI가 필요하므로 노트북에서 bag을 재생하며 쓴다.
"""
import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import Image

from lane_perception.masks import HsvMask

WIN = 'hsv_tuner (s: 값 출력, q: 종료)'
BARS = (('h_min', 18, 179), ('h_max', 35, 179), ('s_min', 80, 255), ('s_max', 255, 255),
        ('v_min', 80, 255), ('v_max', 255, 255))


class Tuner(Node):
    def __init__(self):
        super().__init__('hsv_tuner')
        topic = self.declare_parameter('image_topic', '/camera/image_raw').value
        self.process_width = int(self.declare_parameter('process_width', 640).value)
        self.roi_top_ratio = float(self.declare_parameter('roi_top_ratio', 0.45).value)
        self.init = {name: int(self.declare_parameter(name, default).value) for name, default, _ in BARS}
        self.bridge = CvBridge()
        self.frame = None
        self.create_subscription(Image, topic, self.on_image, QoSProfile(depth=1))  # 큰 영상은 reliable로 (node.py 참고)
        self.get_logger().info(f'{topic} 구독 중. 영상이 오면 창이 갱신됩니다')

    def on_image(self, msg):
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w = img.shape[:2]
        ph = int(round(h * self.process_width / float(w)))
        self.frame = cv2.resize(img, (self.process_width, ph), interpolation=cv2.INTER_AREA)


def main():
    rclpy.init()
    node = Tuner()
    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    for name, _, maxv in BARS:
        cv2.createTrackbar(name, WIN, node.init[name], maxv, lambda _v: None)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            if node.frame is not None:
                v = {name: cv2.getTrackbarPos(name, WIN) for name, _, _ in BARS}
                img = node.frame
                top = int(img.shape[0] * node.roi_top_ratio)
                mask = np.zeros(img.shape[:2], np.uint8)
                mask[top:] = HsvMask(**v)(img[top:])
                left = img.copy()
                cv2.line(left, (0, top), (left.shape[1] - 1, top), (0, 255, 0), 1)
                cv2.imshow(WIN, np.hstack([left, cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)]))
            key = cv2.waitKey(1) & 0xFF
            if key == ord('s'):
                v = {name: cv2.getTrackbarPos(name, WIN) for name, _, _ in BARS}
                print('\n# lane_perception.yaml 에 붙여넣기')
                for name, _, _ in BARS:
                    print(f'    {name}: {v[name]}')
            elif key in (ord('q'), 27):
                break
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
