"""점유 격자 → 통로 폭, 여유 거리 (ROS 의존성 없음). 구현명세서 7.2 '경로 생성' 3·5단계.

- 장애물 이미지: 점유값 ≥ occ_threshold(65) 또는 미지(−1) → 장애물, 1칸 팽창.
- 여유 거리(clearance): 빈 칸에서 가장 가까운 장애물 칸까지의 유클리드 거리 [m] (cv2.distanceTransform,
  칸 중심 사이 거리, 이중선형 보간). 팽창한 장애물 기준이라 실제 장애물 표면까지 거리보다 작게(보수적으로) 나온다.
- 통로: 기준점에서 법선 ±방향으로 장애물을 만날 때까지의 거리 w_left, w_right (명세서).
  경계는 명세서의 [−(w_right − margin), w_left − margin] 과, 법선 위에서 여유 거리 ≥ margin 인 연속 구간의
  교집합으로 정한다. 법선 방향만 보면 박스 모서리처럼 비스듬히 가까운 장애물을 놓치기 때문이다.
"""
import math

import cv2
import numpy as np


class GridMap:
    def __init__(self, data, resolution, origin_x, origin_y, origin_yaw=0.0,
                 occ_threshold=65, unknown_is_obstacle=True, inflate_cells=1):
        self.data = np.asarray(data, dtype=np.int16)
        self.height, self.width = self.data.shape
        self.res = float(resolution)
        self.ox, self.oy, self.oyaw = float(origin_x), float(origin_y), float(origin_yaw)
        obs = self.data >= occ_threshold
        if unknown_is_obstacle:
            obs |= self.data < 0
        obs = obs.astype(np.uint8)
        if inflate_cells > 0:
            k = 2 * int(inflate_cells) + 1
            obs = cv2.dilate(obs, np.ones((k, k), np.uint8))
        self.obstacle = obs.astype(bool)
        free = (~self.obstacle).astype(np.uint8)
        self.dist = cv2.distanceTransform(free, cv2.DIST_L2, cv2.DIST_MASK_PRECISE).astype(float) * self.res

    @classmethod
    def from_msg(cls, msg, **kw):
        q = msg.info.origin.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        data = np.asarray(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        return cls(data, msg.info.resolution, msg.info.origin.position.x, msg.info.origin.position.y, yaw, **kw)

    def _to_cell(self, xy):
        """월드 (N,2) → 연속 칸 좌표 (열 u, 행 v). 칸 (r, c)의 중심이 (c, r)."""
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        dx, dy = xy[:, 0] - self.ox, xy[:, 1] - self.oy
        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        return lx / self.res - 0.5, ly / self.res - 0.5

    def is_obstacle(self, xy):
        u, v = self._to_cell(xy)
        c, r = np.rint(u).astype(int), np.rint(v).astype(int)
        inside = (c >= 0) & (c < self.width) & (r >= 0) & (r < self.height)
        out = np.ones(len(c), dtype=bool)
        out[inside] = self.obstacle[r[inside], c[inside]]
        return out

    def clearance(self, xy):
        """여유 거리 [m] (이중선형 보간, 격자 밖은 0)."""
        u, v = self._to_cell(xy)
        c0, r0 = np.floor(u).astype(int), np.floor(v).astype(int)
        fu, fv = u - c0, v - r0
        inside = (c0 >= 0) & (c0 + 1 < self.width) & (r0 >= 0) & (r0 + 1 < self.height)
        out = np.zeros(len(u))
        ci, ri, a, b = c0[inside], r0[inside], fu[inside], fv[inside]
        d = self.dist
        out[inside] = ((1 - a) * (1 - b) * d[ri, ci] + a * (1 - b) * d[ri, ci + 1]
                       + (1 - a) * b * d[ri + 1, ci] + a * b * d[ri + 1, ci + 1])
        # 장애물 칸 위의 점은 보간값과 관계없이 0
        out[self.is_obstacle(np.asarray(xy, dtype=float).reshape(-1, 2))] = 0.0
        return out


def fix_reference(ref, normals, grid, search=0.3):
    """장애물 칸 위에 있는 기준점을 법선 ±search 안의 가장 가까운 빈 칸으로 옮긴다.

    반환: (고친 기준점, 옮긴 점 개수). 못 고치는 점이 있으면 ValueError.
    """
    ref = np.asarray(ref, dtype=float).copy()
    bad = np.where(grid.is_obstacle(ref))[0]
    step = grid.res / 2.0
    offs = np.arange(step, search + 1e-9, step)
    order = np.ravel(np.column_stack([offs, -offs]))          # +δ, −δ, +2δ, −2δ, ... 가까운 순
    for i in bad:
        cand = ref[i] + order[:, None] * normals[i][None, :]
        ok = ~grid.is_obstacle(cand)
        if not np.any(ok):
            raise ValueError(f'기준점 {i} ({ref[i, 0]:.2f}, {ref[i, 1]:.2f})이 장애물 안이고 ±{search} m 안에 빈 칸이 없음')
        ref[i] = cand[np.argmax(ok)]
    return ref, len(bad)


def corridor_bounds(ref, normals, grid, margin, max_corridor=1.5):
    """기준점별 통로 → dict(w_left, w_right, lo, hi, fixed).

    lo/hi: 법선 방향 이동량 d의 범위 (+ = 왼쪽). 허용 구간이 없으면 fixed=True, lo = hi = 0
    (1바퀴에 실제로 지나간 위치에 고정).
    """
    ref = np.asarray(ref, dtype=float)
    n_pts = len(ref)
    step = grid.res / 2.0
    K = int(math.ceil(max_corridor / step))
    k_idx = np.arange(-K, K + 1)
    offs = k_idx * step                                        # (2K+1,)
    samples = ref[:, None, :] + offs[None, :, None] * normals[:, None, :]
    flat = samples.reshape(-1, 2)
    obs = grid.is_obstacle(flat).reshape(n_pts, -1)
    clr = grid.clearance(flat).reshape(n_pts, -1)

    def first_hit(block):
        hit = block.any(axis=1)
        idx = np.argmax(block, axis=1)
        return hit, idx

    pos = obs[:, K + 1:]                                       # +step, +2step, ...
    neg = obs[:, :K][:, ::-1]                                  # −step, −2step, ...
    hit_l, i_l = first_hit(pos)
    hit_r, i_r = first_hit(neg)
    w_left = np.where(hit_l, (i_l + 1) * step, max_corridor)
    w_right = np.where(hit_r, (i_r + 1) * step, max_corridor)

    lo = np.zeros(n_pts)
    hi = np.zeros(n_pts)
    fixed = np.zeros(n_pts, dtype=bool)
    for i in range(n_pts):
        valid = (offs > -w_right[i]) & (offs < w_left[i]) & (clr[i] >= margin)
        lo_spec, hi_spec = -(w_right[i] - margin), w_left[i] - margin
        valid &= (offs >= lo_spec - 1e-9) & (offs <= hi_spec + 1e-9)
        if not valid.any():
            fixed[i] = True
            continue
        # 0을 포함하는(없으면 0에 가장 가까운) 연속 구간
        idx = np.where(valid)[0]
        runs = np.split(idx, np.where(np.diff(idx) > 1)[0] + 1)
        best = min(runs, key=lambda r: 0.0 if offs[r[0]] <= 0.0 <= offs[r[-1]] else min(abs(offs[r[0]]), abs(offs[r[-1]])))
        lo[i], hi[i] = offs[best[0]], offs[best[-1]]
        if hi[i] - lo[i] < 1e-9:
            fixed[i] = True
            lo[i] = hi[i] = 0.0
    return {'w_left': w_left, 'w_right': w_right, 'lo': lo, 'hi': hi, 'fixed': fixed}


def nearest_index(points, ref):
    """points (M,2) 각각에 가장 가까운 ref (N,2) 인덱스."""
    points = np.asarray(points, dtype=float).reshape(-1, 2)
    d2 = ((points[:, None, :] - ref[None, :, :]) ** 2).sum(axis=2)
    return np.argmin(d2, axis=1)


def verify_clearance(path, grid, ref, ref_clear, margin, tol=0.02, ds=0.05):
    """경로를 ds 간격으로 촘촘히 보고 여유 거리 확인 → (통과 여부, 최소 여유 거리, 최소 (여유 − 요구)).

    요구치 = min(margin, 가장 가까운 기준점의 여유 거리) − tol.
    1바퀴에 실제로 margin보다 가깝게 지나간 곳(좁은 곳)은 그때의 여유 거리까지만 요구한다
    (그 점은 기준선 위치에 고정되므로 명세서의 '좁으면 지나간 위치에 고정' 규칙과 일관).
    """
    from lap_planner.reference import resample_closed
    dense, _ = resample_closed(path, ds)
    clr = grid.clearance(dense)
    req = np.minimum(margin, np.asarray(ref_clear)[nearest_index(dense, ref)]) - tol
    slack = clr - req
    return bool(np.all(slack >= 0.0)), float(clr.min()), float(slack.min())
