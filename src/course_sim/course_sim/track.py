"""시뮬레이션 트랙 형상 (ROS 의존성 없음).

공지 5쪽 그림처럼 폐루프 타원: 직선 + 반원 2개, 반시계(좌회전).
- 카메라 구간: 아래 직선 일부 + 오른쪽 커브 앞부분 (약 1/4) — 좌/우 노란 테이프만, 파이프 없음. 차선도 커브를 따라 휜다
- LiDAR 구간: 나머지 — 좌/우 덕트 파이프 + 박스
좌표: world 프레임, 출발점 (0, −R), 진행 방향 +x. s = 중심선 호 길이, d = 횡 위치(+ = 진행 방향 왼쪽 = 트랙 안쪽).

cam_start, cam_end: 카메라 구간(노란 테이프) s 범위 [m]. cam_start는 음수면 출발선 뒤쪽(L + cam_start).
  기본: 출발선 2 m 뒤 ~ 오른쪽 커브의 35% 지점 (8.75 m, 트랙의 28%).
pipe_gap: 테이프 끝과 파이프 시작 사이 간격 [m] (0 = 딱 붙음). 기본 0.3 m.
  주의: 현재 제어 노드(lane_follower + mode_manager)는 파이프가 차 옆에 오기 전에 차선을 놓치면 덕트 입구에서
  멈춘다 (README '알려진 문제').
"""
import math

import numpy as np


class Track:
    def __init__(self, straight=8.0, radius=2.5, half_width=0.8, wall_t=0.15, cam_start=-2.0, cam_end=None,
                 pipe_gap=0.3, box_size=0.4, box_seed=-1):
        self.straight = float(straight)
        self.R = float(radius)
        self.half_w = float(half_width)
        self.wall_t = float(wall_t)
        self.half_s = self.straight / 2.0
        self.arc = math.pi * self.R
        self.L = 2.0 * self.straight + 2.0 * self.arc
        self.cam_start = float(cam_start) % self.L
        self.cam_end = (self.half_s + 0.35 * self.arc) if cam_end is None or cam_end < 0 else float(cam_end)
        self.cam_len = (self.cam_end - self.cam_start) % self.L
        self.gap = float(pipe_gap)
        self.box_size = float(box_size)
        self.boxes = self.make_boxes(box_seed)

    # ------------------------------------------------------------------ 중심선
    def centerline(self, s):
        """→ (x, y, 진행 방향)."""
        s = s % self.L
        hs, R, arc = self.half_s, self.R, self.arc
        if s < hs:
            return s, -R, 0.0
        s -= hs
        if s < arc:
            th = -math.pi / 2 + s / R
            return hs + R * math.cos(th), R * math.sin(th), th + math.pi / 2
        s -= arc
        if s < self.straight:
            return hs - s, R, math.pi
        s -= self.straight
        if s < arc:
            th = math.pi / 2 + s / R
            return -hs + R * math.cos(th), R * math.sin(th), th + math.pi / 2
        s -= arc
        return -hs + s, -R, 0.0

    def offset_point(self, s, d):
        x, y, h = self.centerline(s)
        return x - d * math.sin(h), y + d * math.cos(h), h

    def project(self, x, y):
        """world 점들 → (s, d) (벡터)."""
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        hs, R, arc, L = self.half_s, self.R, self.arc, self.L
        s = np.zeros_like(x)
        d = np.zeros_like(x)
        straight = np.abs(x) <= hs
        bottom = straight & (y < 0)
        top = straight & (y >= 0)
        s[bottom] = np.mod(x[bottom], L)
        d[bottom] = y[bottom] + R
        s[top] = hs + arc + (hs - x[top])
        d[top] = R - y[top]
        right = x > hs
        th = np.arctan2(y[right], x[right] - hs)
        s[right] = hs + R * (th + math.pi / 2)
        d[right] = R - np.hypot(x[right] - hs, y[right])
        left = x < -hs
        th = np.arctan2(y[left], x[left] + hs)
        th = np.where(th > 0, th, th + 2 * math.pi)
        s[left] = hs + arc + self.straight + R * (th - math.pi / 2)
        d[left] = R - np.hypot(x[left] + hs, y[left])
        return s, d

    # ------------------------------------------------------------------ 구간
    def _in_range(self, s, lo, length):
        return np.mod(np.asarray(s, dtype=float) - lo, self.L) < length

    def in_camera(self, s):
        """카메라 구간(노란 테이프가 있는 곳)."""
        return self._in_range(s, self.cam_start, self.cam_len)

    def has_pipe(self, s):
        """파이프가 있는 s: 카메라 구간과 그 양 끝 pipe_gap을 뺀 나머지."""
        return ~self._in_range(s, self.cam_start - self.gap, self.cam_len + 2.0 * self.gap)

    def _split(self, lo, length):
        lo = lo % self.L
        hi = lo + length
        return [(lo, hi)] if hi <= self.L else [(lo, self.L), (0.0, hi - self.L)]

    def pipe_ranges(self):
        """파이프가 있는 s 구간 [(시작, 끝)] (시각화용)."""
        return self._split(self.cam_end + self.gap, self.L - self.cam_len - 2.0 * self.gap)

    def lane_ranges(self):
        """노란 테이프가 있는 s 구간."""
        return self._split(self.cam_start, self.cam_len)

    # ------------------------------------------------------------------ 박스
    def make_boxes(self, seed):
        """(s, d) 목록. seed < 0 이면 고정 배치(공지 그림과 비슷하게 3개), 아니면 LiDAR 구간에 무작위 3개."""
        if seed is None or seed < 0:
            return [(10.0, 0.35), (15.5, -0.35), (23.5, 0.35)]   # 오른쪽 커브 끝, 위 직선, 왼쪽 커브
        rng = np.random.default_rng(int(seed))
        lo = self.cam_end + self.gap + 1.0                         # 파이프 구간 안쪽 (입구·출구 1 m 제외)
        hi = lo + self.L - self.cam_len - 2.0 * self.gap - 2.0
        for _ in range(1000):
            ss = np.sort(rng.uniform(lo, hi, 3))
            if np.all(np.diff(ss) >= 5.0):
                break
        ss = np.mod(ss, self.L)
        return [(float(s), float(rng.choice([-0.35, 0.35]))) for s in ss]

    def box_corners(self, s, d):
        cx, cy, h = self.offset_point(s, d)
        c, sn = math.cos(h), math.sin(h)
        hs = self.box_size / 2.0
        return np.array([[cx + c * dx - sn * dy, cy + sn * dx + c * dy]
                         for dx, dy in ((hs, hs), (-hs, hs), (-hs, -hs), (hs, -hs))])

    def in_box(self, x, y):
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        out = np.zeros(x.shape, dtype=bool)
        hs = self.box_size / 2.0
        for s, d in self.boxes:
            cx, cy, h = self.offset_point(s, d)
            c, sn = math.cos(h), math.sin(h)
            lx = c * (x - cx) + sn * (y - cy)
            ly = -sn * (x - cx) + c * (y - cy)
            out |= (np.abs(lx) <= hs) & (np.abs(ly) <= hs)
        return out

    # ------------------------------------------------------------------ 점유 격자 (LiDAR·충돌용)
    def occupancy(self, res=0.02, margin=1.5):
        """→ (bool 격자 [행=y, 열=x], 원점 x, 원점 y, 해상도). 파이프 + 박스."""
        x0 = -self.half_s - self.R - self.half_w - margin
        y0 = -self.R - self.half_w - margin
        w = int(math.ceil(2 * -x0 / res))
        h = int(math.ceil(2 * -y0 / res))
        cx = x0 + (np.arange(w) + 0.5) * res
        cy = y0 + (np.arange(h) + 0.5) * res
        gx, gy = np.meshgrid(cx, cy)
        s, d = self.project(gx, gy)
        wall = (np.abs(d) > self.half_w) & (np.abs(d) <= self.half_w + self.wall_t) & self.has_pipe(s)
        grid = wall | self.in_box(gx, gy)
        return grid, x0, y0, res
