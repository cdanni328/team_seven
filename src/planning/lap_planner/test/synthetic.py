"""합성 시나리오 (구현명세서 7.2 단위 테스트): 타원 트랙 + 박스 3개 + 지그재그 1바퀴 주행 경로.

트랙: 직선 8 m + 반지름 2.5 m 반원 2개 (중심선 길이 약 31.7 m), 통로 폭 1.6 m, 반시계(좌회전).
출발: (0, −2.5), 진행 방향 +x. 횡방향 + = 진행 방향 왼쪽.
지도: 해상도 0.05 m, 통로 = 빈 칸(0), 통로 양옆 0.15 m 띠 = 벽(100), 나머지 = 미지(−1), 박스 = 100.
"""
import math

import numpy as np

STRAIGHT = 8.0
R = 2.5
HALF_W = 0.8
WALL_T = 0.15
RES = 0.05
HALF_S = STRAIGHT / 2.0
ARC = math.pi * R
L = 2.0 * STRAIGHT + 2.0 * ARC
X0, Y0 = -7.5, -4.5
W_CELLS, H_CELLS = 300, 180

# (중심선 s [m], 횡 위치 [m], 한 변 [m]) — 박스 반대쪽으로 지나갈 공간이 남게 배치
BOXES = [(6.0, 0.35, 0.4), (15.0, -0.35, 0.4), (23.5, 0.35, 0.4)]


def centerline(s):
    """중심선 위 (x, y, 진행 방향)."""
    s = s % L
    if s < HALF_S:
        return s, -R, 0.0
    s -= HALF_S
    if s < ARC:
        th = -math.pi / 2 + s / R
        return HALF_S + R * math.cos(th), R * math.sin(th), th + math.pi / 2
    s -= ARC
    if s < STRAIGHT:
        return HALF_S - s, R, math.pi
    s -= STRAIGHT
    if s < ARC:
        th = math.pi / 2 + s / R
        return -HALF_S + R * math.cos(th), R * math.sin(th), th + math.pi / 2
    s -= ARC
    return -HALF_S + s, -R, 0.0


def offset_point(s, lat):
    x, y, h = centerline(s)
    return x - lat * math.sin(h), y + lat * math.cos(h), h


def dist_to_centerline(x, y):
    x, y = np.asarray(x, dtype=float), np.asarray(y, dtype=float)
    ax = np.abs(x)
    return np.where(ax <= HALF_S, np.abs(np.abs(y) - R), np.abs(np.hypot(ax - HALF_S, y) - R))


def box_corners(s, lat, size):
    cx, cy, h = offset_point(s, lat)
    c, sn = math.cos(h), math.sin(h)
    hs = size / 2.0
    return np.array([[cx + c * dx - sn * dy, cy + sn * dx + c * dy] for dx, dy in
                     ((hs, hs), (-hs, hs), (-hs, -hs), (hs, -hs))])


def dist_to_boxes(pts, boxes=BOXES):
    """점들에서 박스(정사각형) 표면까지 최소 거리 (정확한 기하)."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    best = np.full(len(pts), np.inf)
    for s, lat, size in boxes:
        cx, cy, h = offset_point(s, lat)
        c, sn = math.cos(h), math.sin(h)
        lx = c * (pts[:, 0] - cx) + sn * (pts[:, 1] - cy)
        ly = -sn * (pts[:, 0] - cx) + c * (pts[:, 1] - cy)
        dx = np.maximum(np.abs(lx) - size / 2, 0.0)
        dy = np.maximum(np.abs(ly) - size / 2, 0.0)
        best = np.minimum(best, np.hypot(dx, dy))
    return best


def make_grid(boxes=BOXES):
    """→ (data (H,W) int16, 해상도, 원점 x, 원점 y)."""
    cx = X0 + (np.arange(W_CELLS) + 0.5) * RES
    cy = Y0 + (np.arange(H_CELLS) + 0.5) * RES
    gx, gy = np.meshgrid(cx, cy)
    d = dist_to_centerline(gx, gy)
    data = np.full((H_CELLS, W_CELLS), -1, dtype=np.int16)
    data[d <= HALF_W] = 0
    data[(d > HALF_W) & (d <= HALF_W + WALL_T)] = 100
    pts = np.stack([gx.ravel(), gy.ravel()], axis=1)
    inside_box = dist_to_boxes(pts, boxes).reshape(gx.shape) <= 1e-9
    data[inside_box] = 100
    return data, RES, X0, Y0


def bump(u, half=1.6):
    """0 근처에서 1, |u| ≥ half 에서 0인 매끄러운 혹."""
    u = np.asarray(u, dtype=float)
    return np.where(np.abs(u) < half, np.cos(np.pi * u / (2 * half)) ** 2, 0.0)


def driven_path(boxes=BOXES, zigzag=0.15, wavelength=3.0, drift=(0.10, 0.11), ds=0.05, extra=0.3):
    """박스 반대쪽으로 피하며 지그재그하는 1바퀴 + 출발선을 extra만큼 지난 점까지.

    drift: 한 바퀴 동안 선형으로 쌓이는 위치 오차(SLAM 보정 전 흉내), 끝점이 시작점에서 |drift|만큼 어긋남.
    반환: (점 (N,2), 각 점의 진행 방향 (N,), 중심선 s (N,))
    """
    ss = np.arange(0.0, L + extra, ds)
    lat = zigzag * np.sin(2 * np.pi * ss / wavelength)
    for s_b, lat_b, _ in boxes:
        u = (ss - s_b + L / 2) % L - L / 2
        lat = lat - np.sign(lat_b) * 0.3 * bump(u)
    pts, hd = [], []
    for s, l in zip(ss, lat):
        x, y, h = offset_point(s, l)
        k = min(s, L) / L
        pts.append((x + drift[0] * k, y + drift[1] * k))
        hd.append(h)
    return np.array(pts), np.array(hd), ss
