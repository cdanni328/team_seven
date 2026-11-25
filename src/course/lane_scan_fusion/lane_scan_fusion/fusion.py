"""카메라 차선 → LiDAR 스캔 가상 벽 (ROS 의존성 없음). 구현명세서 6.3.

왜 기억(memory)이 필요한가: 카메라는 앞쪽 0.3~3 m만 본다. 지금 프레임의 차선만 넣으면 차가 지나간 뒤
옆·뒤를 향한 LiDAR 빔이 그 차선 자리를 '비어 있음'으로 덮어써 지도에서 차선이 지워진다.
그래서 최근 본 차선 점을 odom 좌표로 기억해 두고, 매 스캔마다 차 주변 차선 전체를 가상 점으로 넣는다.
"""
import math

import numpy as np


class LaneMemory:
    """최근 본 차선 점 (odom 좌표). grid 격자 한 칸에 점 하나만 남긴다(가장 최근 관측)."""

    def __init__(self, grid=0.05, radius=4.0, max_age=5.0):
        self.grid = float(grid)
        self.radius = float(radius)
        self.max_age = float(max_age)
        self.cells = {}                     # (ix, iy) → (x, y, t)

    def add(self, pts_odom, t):
        pts = np.asarray(pts_odom, dtype=float).reshape(-1, 2)
        if len(pts) == 0:
            return
        keys = np.floor(pts / self.grid).astype(np.int64)
        for (kx, ky), (x, y) in zip(keys.tolist(), pts.tolist()):
            self.cells[(kx, ky)] = (x, y, float(t))

    def prune(self, center_xy, now):
        cx, cy = float(center_xy[0]), float(center_xy[1])
        r2 = self.radius * self.radius
        dead = [k for k, (x, y, t) in self.cells.items()
                if (x - cx) ** 2 + (y - cy) ** 2 > r2 or now - t > self.max_age]
        for k in dead:
            del self.cells[k]

    def points(self):
        if not self.cells:
            return np.zeros((0, 2))
        return np.array([(x, y) for x, y, _ in self.cells.values()], dtype=float)

    def __len__(self):
        return len(self.cells)


def quat_to_rot(x, y, z, w):
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def transform_xy(pts, R, t):
    """바닥 점 (x, y, 0)을 3D 변환한 뒤 x, y만 돌려준다 (LiDAR가 뒤집혀 달려도 맞게)."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return np.zeros((0, 2))
    p3 = np.hstack([pts, np.zeros((len(pts), 1))])
    out = p3 @ np.asarray(R, dtype=float).T + np.asarray(t, dtype=float)
    return out[:, :2]


def is_full_circle(n, angle_inc):
    return n > 0 and angle_inc > 0 and abs(n * angle_inc - 2.0 * math.pi) < 2.0 * angle_inc


def fuse_scan(ranges, angle_min, angle_inc, range_min, range_max, pts_laser, grid=0.05):
    """LiDAR 거리 + laser 좌표 가상 점 → (합친 거리 float32 배열, 가상 점으로 바뀐 빔 bool 배열).

    - 한 점은 각도 폭 atan2(grid, r)만큼(±절반) 이웃 빔까지 채운다.
    - fused[i] = min(lidar[i], lane[i]). LiDAR 값이 inf/NaN/0이면 +inf로 보고 비교한다.
    - 가상 점이 없는 빔은 원래 값을 그대로 둔다.
    - 360° 스캔이면 각도 경계(±π)를 넘어 감는다.
    """
    r_in = np.asarray(ranges, dtype=np.float32)
    n = len(r_in)
    fused = r_in.copy()
    replaced = np.zeros(n, dtype=bool)
    pts = np.asarray(pts_laser, dtype=float).reshape(-1, 2)
    if n == 0 or len(pts) == 0 or not angle_inc > 0:
        return fused, replaced

    lidar = r_in.astype(float)
    lidar[~np.isfinite(lidar) | (lidar <= 0.01)] = np.inf

    r = np.hypot(pts[:, 0], pts[:, 1])
    keep = (r >= max(float(range_min), 1e-3)) & (r <= float(range_max))
    if not np.any(keep):
        return fused, replaced
    r = r[keep]
    a = np.arctan2(pts[keep, 1], pts[keep, 0])
    full = is_full_circle(n, angle_inc)
    rel = a - angle_min
    if full:
        rel = np.mod(rel, 2.0 * math.pi)
    center = np.rint(rel / angle_inc).astype(np.int64)
    half = np.ceil(np.arctan2(grid, r) / 2.0 / angle_inc).astype(np.int64)
    k = int(half.max())
    offs = np.arange(-k, k + 1, dtype=np.int64)
    idx = center[:, None] + offs[None, :]
    valid = np.abs(offs)[None, :] <= half[:, None]
    if full:
        idx = np.mod(idx, n)
    else:
        valid &= (idx >= 0) & (idx < n)
    lane = np.full(n, np.inf)
    rr = np.broadcast_to(r[:, None], idx.shape)
    np.minimum.at(lane, idx[valid], rr[valid])

    replaced = lane < lidar
    fused[replaced] = lane[replaced].astype(np.float32)
    return fused, replaced
