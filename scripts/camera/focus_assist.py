#!/usr/bin/env python3
"""focus_assist: 카메라 원본 영상을 보며 렌즈 초점·조리개를 맞추는 도구.

센서를 띄운 상태에서 실행한다 (카메라 토픽만 필요, 차는 움직이지 않는다):
  ros2 launch course_bringup sensors_launch.py use_rviz:=false
  python3 ~/team_seven/scripts/camera/focus_assist.py            # 기본 토픽 /camera/image_raw
  python3 ~/team_seven/scripts/camera/focus_assist.py --topic /flir_camera/image_raw

화면:
  - 영역별 선명도(Laplacian 분산, 클수록 선명)와 최고값 대비 % 막대. 초점 링을 천천히 돌려
    중간(MID) 영역 %가 가장 클 때 멈춘 뒤, NEAR/FAR도 충분히 선명한지 본다.
  - 밝기(평균)와 포화(255 근처) 픽셀 비율: 조리개를 맞출 때 본다. 노란 테이프가 하얗게 날아가면(포화↑) 조인다.
조작:
  마우스 드래그 = 사용자 영역(USER) 지정 (예: 테이프 모서리), r = 최고값 초기화, c = 사용자 영역 지우기,
  s = 현재 화면 저장, q/ESC = 종료
주의: 선명도 수치는 밝기에 따라 달라지므로 조명·노출이 일정할 때 비교한다
      (자동 노출이면 조리개를 돌릴 때 수치가 흔들린다. 초점은 조리개를 정한 뒤 맞춘다).
"""
import argparse
import datetime
import os
import sys
import time

import cv2
import numpy as np

WIN = 'focus_assist (drag: USER area, r: reset peak, c: clear, s: save, q: quit)'
DISP_W = 1280


def sharpness(gray):
    if gray.size == 0:
        return 0.0
    return float(cv2.Laplacian(gray, cv2.CV_64F, ksize=3).var())


class FocusAssist:
    def __init__(self, w, h):
        self.w, self.h = w, h
        # 기본 영역: 차선을 보는 화면 아래쪽 기준. 위에서부터 FAR(먼 바닥) / MID / NEAR(가까운 바닥)
        bw = int(w * 0.30)
        x0 = (w - bw) // 2
        self.areas = {
            'FAR': (x0, int(h * 0.38), bw, int(h * 0.14)),
            'MID': (x0, int(h * 0.58), bw, int(h * 0.14)),
            'NEAR': (x0, int(h * 0.80), bw, int(h * 0.14)),
        }
        self.colors = {'FAR': (255, 160, 0), 'MID': (0, 255, 0), 'NEAR': (0, 160, 255), 'USER': (255, 0, 255)}
        self.peak = {}
        self.hist = {}
        self.drag = None
        self.scale = 1.0

    def reset(self):
        self.peak.clear()
        self.hist.clear()

    def on_mouse(self, event, x, y, _flags, _param):
        x, y = int(x / self.scale), int(y / self.scale)
        if event == cv2.EVENT_LBUTTONDOWN:
            self.drag = (x, y, x, y)
        elif event == cv2.EVENT_MOUSEMOVE and self.drag is not None:
            self.drag = (self.drag[0], self.drag[1], x, y)
        elif event == cv2.EVENT_LBUTTONUP and self.drag is not None:
            x0, y0, x1, y1 = self.drag
            self.drag = None
            if abs(x1 - x0) > 10 and abs(y1 - y0) > 10:
                self.areas['USER'] = (min(x0, x1), min(y0, y1), abs(x1 - x0), abs(y1 - y0))
                self.peak.pop('USER', None)
                self.hist.pop('USER', None)

    def draw(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        self.scale = DISP_W / float(self.w)
        vis = cv2.resize(bgr, (DISP_W, int(self.h * self.scale)), interpolation=cv2.INTER_AREA)
        lines = []
        for name, (x, y, w, h) in self.areas.items():
            v = sharpness(gray[y:y + h, x:x + w])
            hs = self.hist.setdefault(name, [])
            hs.append(v)
            del hs[:-5]
            v = float(np.mean(hs))                       # 5프레임 평균 (잡음 완화)
            self.peak[name] = max(self.peak.get(name, 0.0), v)
            pct = 100.0 * v / self.peak[name] if self.peak[name] > 0 else 0.0
            c = self.colors[name]
            p0 = (int(x * self.scale), int(y * self.scale))
            p1 = (int((x + w) * self.scale), int((y + h) * self.scale))
            cv2.rectangle(vis, p0, p1, c, 2)
            cv2.putText(vis, name, (p0[0] + 4, p0[1] + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.7, c, 2)
            lines.append((name, v, pct, c))
        if self.drag is not None:
            x0, y0, x1, y1 = self.drag
            cv2.rectangle(vis, (int(x0 * self.scale), int(y0 * self.scale)),
                          (int(x1 * self.scale), int(y1 * self.scale)), self.colors['USER'], 1)

        # 왼쪽 위 패널: 선명도 막대 + 밝기
        panel_h = 40 + 34 * len(lines) + 40
        cv2.rectangle(vis, (0, 0), (430, panel_h), (0, 0, 0), -1)
        cv2.putText(vis, 'sharpness (now / peak %)', (10, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (255, 255, 255), 1)
        for i, (name, v, pct, c) in enumerate(lines):
            yy = 40 + 34 * i
            cv2.putText(vis, f'{name:4s} {v:8.0f}', (10, yy + 22), cv2.FONT_HERSHEY_SIMPLEX, 0.65, c, 2)
            bx, bw = 190, 230
            cv2.rectangle(vis, (bx, yy + 6), (bx + bw, yy + 26), (80, 80, 80), 1)
            cv2.rectangle(vis, (bx, yy + 6), (bx + int(bw * min(pct, 100.0) / 100.0), yy + 26), c, -1)
            cv2.putText(vis, f'{pct:3.0f}%', (bx + bw - 52, yy + 23), cv2.FONT_HERSHEY_SIMPLEX, 0.55,
                        (255, 255, 255), 1)
        mean = float(gray.mean())
        sat = 100.0 * float(np.mean(bgr.max(axis=2) >= 250))
        warn = '  <- too dark: open iris' if mean < 60 else ('  <- saturated: close iris' if sat > 2.0 else '')
        cv2.putText(vis, f'brightness {mean:5.1f}/255  saturated {sat:4.1f}%{warn}', (10, panel_h - 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 255) if warn else (255, 255, 255), 1)
        return vis, lines, mean, sat


def main():
    ap = argparse.ArgumentParser(description='렌즈 초점·조리개 맞추기 도우미')
    ap.add_argument('--topic', default='/camera/image_raw')
    args = ap.parse_args()

    import rclpy
    from rclpy.qos import QoSProfile
    from sensor_msgs.msg import Image

    rclpy.init()
    node = rclpy.create_node('focus_assist')
    latest = {'img': None}

    def cb(msg):
        if msg.encoding in ('bgr8', 'rgb8'):
            a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
            a = a.reshape(msg.height, msg.width, 3)
            latest['img'] = cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == 'rgb8' else a.copy()
        elif msg.encoding.startswith('bayer_'):
            a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
            code = {'bayer_rggb8': cv2.COLOR_BayerBG2BGR, 'bayer_bggr8': cv2.COLOR_BayerRG2BGR,
                    'bayer_gbrg8': cv2.COLOR_BayerGR2BGR, 'bayer_grbg8': cv2.COLOR_BayerGB2BGR}[msg.encoding]
            latest['img'] = cv2.cvtColor(a, code)
        elif msg.encoding == 'mono8':
            a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width]
            latest['img'] = cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
        else:
            node.get_logger().warn(f'지원하지 않는 인코딩 {msg.encoding}', throttle_duration_sec=5.0)

    node.create_subscription(Image, args.topic, cb, QoSProfile(depth=1))   # 큰 영상은 reliable
    print(f'{args.topic} 기다리는 중... (센서 launch가 떠 있어야 합니다)')

    fa = None
    cv2.namedWindow(WIN, cv2.WINDOW_AUTOSIZE)
    t_print = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)
            img = latest['img']
            if img is None:
                if cv2.waitKey(30) & 0xFF in (ord('q'), 27):
                    break
                continue
            if fa is None or (fa.w, fa.h) != (img.shape[1], img.shape[0]):
                fa = FocusAssist(img.shape[1], img.shape[0])
                cv2.setMouseCallback(WIN, fa.on_mouse)
                print(f'영상 {fa.w}x{fa.h}. 초점 링을 천천히 돌리며 MID 막대가 가장 길 때 멈추세요')
            vis, lines, mean, sat = fa.draw(img)
            cv2.imshow(WIN, vis)
            if time.monotonic() - t_print > 1.0:            # 화면을 못 보는 경우를 위해 터미널에도
                t_print = time.monotonic()
                txt = '  '.join(f'{n} {v:.0f} ({p:.0f}%)' for n, v, p, _ in lines)
                print(f'\r{txt}  밝기 {mean:.0f} 포화 {sat:.1f}%   ', end='', flush=True)
            key = cv2.waitKey(1) & 0xFF
            if key in (ord('q'), 27):
                break
            if key == ord('r'):
                fa.reset()
            elif key == ord('c'):
                fa.areas.pop('USER', None)
                fa.peak.pop('USER', None)
            elif key == ord('s'):
                path = os.path.expanduser(f'~/focus_{datetime.datetime.now():%H%M%S}.png')
                cv2.imwrite(path, vis)
                print(f'\n저장: {path}')
    finally:
        print()
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
