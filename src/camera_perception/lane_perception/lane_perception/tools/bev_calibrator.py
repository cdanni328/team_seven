"""bev_calibrator: 바닥 직사각형 테이프의 꼭짓점 4개를 클릭해 BEV homography를 만든다.

준비: 차 앞 바닥에 직사각형(예: x 0.6~1.6 m, y ±0.4 m)을 테이프로 붙이고, 각 꼭짓점의
      base_link 좌표(후륜축 중심 기준, x 앞, y 왼쪽, 단위 m)를 줄자로 잰다.

  ros2 run lane_perception bev_calibrator                       # 카메라 토픽에서 (c로 화면 정지)
  ros2 run lane_perception bev_calibrator --image frame.png     # 저장된 사진에서
  옵션: --topic /camera/image_raw  --process-width 640  --output <경로>  --reach 3.0
        --camera-info-topic /camera/camera_info   (토픽 모드 왜곡 보정용, 기본)
        --camera-info <ost.yaml>                 (사진 모드 왜곡 보정용, 또는 토픽 대신 파일)
        --no-undistort                           (왜곡 보정 없이 원본 픽셀로. 권장하지 않음)

기본은 camera_info(K, D)로 렌즈 왜곡을 보정한 영상을 띄우고, 그 위에서 찍은 점으로 homography를 만들어
rectified: true로 저장한다. lane_perception_node와 bev_view도 같은 camera_info로 보정한 뒤 이 H를 쓴다.

창 조작: c = 지금 화면 정지(토픽 모드), 왼쪽 클릭 = 꼭짓점 추가(4개), r = 다시, Enter = 확정, q = 취소.
확정하면 터미널에서 각 점의 x y [m]를 입력한다. 결과는 --output(기본: 워크스페이스 루트에서 실행하면
src/camera_perception/lane_perception/config/bev_homography.yaml)에 저장한다. 저장 후 다시 빌드할 필요는 없다
(--symlink-install 빌드 기준). 처리 해상도(process_width)는 lane_perception.yaml과 같아야 한다.
"""
import argparse
import datetime
import os
import sys

import cv2
import numpy as np

from lane_perception.geometry import (Homography, Undistorter, compute_homography, ground_to_pixels, load_camera_info_yaml,
                                      pixels_to_ground, save_homography, undistorter_from_info)

WIN = 'bev_calibrator (c: 정지, 클릭: 점, r: 다시, Enter: 확정, q: 취소)'


def default_output():
    src = os.path.join('src', 'camera_perception', 'lane_perception', 'config')
    if os.path.isdir(src):
        return os.path.join(src, 'bev_homography.yaml')
    return 'bev_homography.yaml'


def resize(img, width):
    h, w = img.shape[:2]
    return cv2.resize(img, (width, int(round(h * width / float(w)))), interpolation=cv2.INTER_AREA)


def grab_from_topic(topic, width, info_topic=None, und=None):
    """토픽 영상을 보여 주다가 c를 누르면 그 프레임을 돌려준다 (q면 None).

    info_topic이 있으면 camera_info로 Undistorter를 만들어 보정 영상을 보여 주고 (보정 프레임, und)를 돌려준다.
    und를 직접 주면(파일에서 읽은 camera_info) 그것으로 보정한다.
    """
    import rclpy
    from cv_bridge import CvBridge
    from rclpy.qos import QoSProfile
    from sensor_msgs.msg import CameraInfo, Image

    rclpy.init()
    node = rclpy.create_node('bev_calibrator')
    bridge = CvBridge()
    latest = {'img': None, 'und': und}

    def cb(msg):
        latest['img'] = resize(bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8'), width)

    def on_info(msg):
        if latest['und'] is None and msg.width > 0 and abs(msg.k[0]) > 1e-9:
            latest['und'] = Undistorter(msg.k, msg.d, msg.p, msg.width, msg.height, width, msg.distortion_model)
            print(f'camera_info 받음 ({msg.width}x{msg.height}, {msg.distortion_model}): 왜곡 보정 영상을 표시합니다')

    node.create_subscription(Image, topic, cb, QoSProfile(depth=1))  # 큰 영상은 reliable로 (node.py 참고)
    if info_topic and und is None:
        node.create_subscription(CameraInfo, info_topic, on_info, QoSProfile(depth=1))
        print(f'{info_topic} 기다리는 중 (왜곡 보정용)')
    print(f'{topic} 구독 중. 바닥 직사각형이 잘 보이면 c를 누르세요')
    frame = None
    need_und = bool(info_topic) or und is not None
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            img = latest['img']
            if img is not None and latest['und'] is not None:
                img = latest['und'].rectify_image(img)
            if img is not None:
                cv2.imshow(WIN, img)
            key = cv2.waitKey(1) & 0xFF
            if key == ord('c') and img is not None:
                if need_und and latest['und'] is None:
                    print('아직 camera_info가 없습니다 (flir_camera.yaml camerainfo_url 확인). 기다리거나 --no-undistort')
                    continue
                frame = img.copy()
                break
            if key in (ord('q'), 27):
                break
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return frame, latest['und']


def click_points(frame):
    pts = []

    def on_mouse(event, x, y, _flags, _param):
        if event == cv2.EVENT_LBUTTONDOWN and len(pts) < 4:
            pts.append((float(x), float(y)))

    cv2.namedWindow(WIN, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(WIN, on_mouse)
    while True:
        vis = frame.copy()
        for i, (u, v) in enumerate(pts):
            cv2.circle(vis, (int(u), int(v)), 5, (0, 0, 255), -1)
            cv2.putText(vis, str(i + 1), (int(u) + 6, int(v) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 0, 255), 2)
        msg = f'{len(pts)}/4 점' + (' - Enter로 확정' if len(pts) == 4 else '')
        cv2.putText(vis, msg, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 0), 2)
        cv2.imshow(WIN, vis)
        key = cv2.waitKey(20) & 0xFF
        if key == ord('r'):
            pts.clear()
        elif key in (13, 10) and len(pts) == 4:
            return pts
        elif key in (ord('q'), 27):
            return None


def ask_ground(points):
    out = []
    print('\n각 점의 base_link 좌표를 입력하세요 (x 앞, y 왼쪽, 단위 m, 예: 0.6 0.4)')
    for i, (u, v) in enumerate(points):
        while True:
            s = input(f'  점 {i + 1} (화면 u={u:.0f}, v={v:.0f}): x y = ').replace(',', ' ').split()
            try:
                x, y = float(s[0]), float(s[1])
                out.append((x, y))
                break
            except (IndexError, ValueError):
                print('    숫자 두 개를 입력하세요')
    return out


def draw_grid(frame, hom):
    vis = frame.copy()
    for x in np.arange(0.5, 3.01, 0.5):
        line = np.stack([np.full(41, x), np.linspace(-1.0, 1.0, 41)], axis=1)
        uv, ok = ground_to_pixels(hom, line)
        uv = uv[ok]
        if len(uv) >= 2:
            cv2.polylines(vis, [np.round(uv).astype(np.int32).reshape(-1, 1, 2)], False, (0, 255, 0), 1)
            cv2.putText(vis, f'{x:.1f}m', tuple(np.round(uv[-1]).astype(int)), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, (0, 255, 0), 1)
    for y in np.arange(-1.0, 1.01, 0.5):
        line = np.stack([np.linspace(0.4, 3.0, 41), np.full(41, y)], axis=1)
        uv, ok = ground_to_pixels(hom, line)
        uv = uv[ok]
        if len(uv) >= 2:
            cv2.polylines(vis, [np.round(uv).astype(np.int32).reshape(-1, 1, 2)], False, (255, 255, 0), 1)
    return vis


def main():
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(sys.argv)[1:]
    except ImportError:
        argv = sys.argv[1:]
    ap = argparse.ArgumentParser(description='바닥 4점으로 BEV homography 만들기')
    ap.add_argument('--image', help='저장된 사진 경로 (없으면 토픽에서)')
    ap.add_argument('--topic', default='/camera/image_raw')
    ap.add_argument('--process-width', type=int, default=640)
    ap.add_argument('--output', default=default_output())
    ap.add_argument('--reach', type=float, default=3.0, help='roi_top_ratio 권장값 계산 기준 거리 [m]')
    ap.add_argument('--camera-info-topic', default='/camera/camera_info', help='왜곡 보정용 camera_info 토픽')
    ap.add_argument('--camera-info', help='camera_info yaml (ost.yaml 형식). 사진 모드에서 왜곡 보정할 때 필수')
    ap.add_argument('--no-undistort', action='store_true', help='왜곡 보정 없이 원본 픽셀로 (권장하지 않음)')
    args = ap.parse_args(argv)

    und = None
    if not args.no_undistort and args.camera_info:
        und = undistorter_from_info(load_camera_info_yaml(args.camera_info), args.process_width)
    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            print(f'사진을 읽지 못함: {args.image}')
            return 1
        if not args.no_undistort and und is None:
            print('사진 모드에서 왜곡 보정하려면 --camera-info <ost.yaml> 이 필요합니다 (또는 --no-undistort)')
            return 1
        frame = resize(img, args.process_width)
        if und is not None:
            if (img.shape[1], img.shape[0]) != und.source_size:
                print(f'사진 크기 {img.shape[1]}x{img.shape[0]} 가 camera_info {und.source_size} 와 다릅니다')
                return 1
            frame = und.rectify_image(frame)
    else:
        info_topic = None if args.no_undistort else args.camera_info_topic
        frame, und = grab_from_topic(args.topic, args.process_width, info_topic, und)
    if frame is None:
        print('취소')
        return 1
    rectified = und is not None
    print('왜곡 보정 영상 기준으로 homography를 만듭니다 (rectified: true)' if rectified else
          '경고: 왜곡 보정 없이 원본 픽셀로 homography를 만듭니다 (rectified: false)')

    pts = click_points(frame)
    cv2.destroyAllWindows()
    if pts is None:
        print('취소')
        return 1
    ground = ask_ground(pts)
    try:
        H = compute_homography(pts, ground)
    except ValueError as e:
        print(f'실패: {e}')
        return 1
    h, w = frame.shape[:2]
    hom = Homography(H, w, h, rectified=rectified)
    back, ok = pixels_to_ground(hom, pts)
    err = np.max(np.hypot(*(back - np.asarray(ground)).T)) if ok.all() else float('inf')
    print(f'\n대응점 재투영 오차 최대 {err * 1000:.2f} mm')

    uv, ok = ground_to_pixels(hom, [[args.reach, 0.0]])
    if ok[0] and und is not None:
        uv = und.rect_to_raw(uv)                 # roi_top_ratio는 원본 영상 기준
    if ok[0] and 0.0 <= uv[0, 1] < h:
        print(f'정면 {args.reach} m가 화면 v={uv[0, 1]:.0f} → roi_top_ratio 권장값 {max(0.0, uv[0, 1] / h - 0.02):.2f}')
    else:
        print(f'정면 {args.reach} m가 화면 밖입니다. 카메라를 더 들거나 --reach를 줄이세요')

    cv2.imshow(WIN, draw_grid(frame, hom))
    print('초록: x = 0.5 m 간격 선, 하늘색: y = 0.5 m 간격 선. 바닥 테이프와 맞는지 확인 후 아무 키나 누르세요')
    cv2.waitKey(0)
    cv2.destroyAllWindows()

    note = (f'bev_calibrator로 생성: {datetime.datetime.now():%Y-%m-%d %H:%M}\n'
            f'처리 해상도 {w}x{h} ' + ('왜곡 보정(rectified) 픽셀' if rectified else '원본 픽셀') +
            ' -> base_link 바닥 좌표 [m]')
    save_homography(args.output, H, w, h, pts, ground, calibrated=True, note=note, rectified=rectified)
    print(f'저장: {os.path.abspath(args.output)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
