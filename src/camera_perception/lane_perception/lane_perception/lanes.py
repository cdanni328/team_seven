"""차선 점 → 좌/우 차선 곡선 → 중심선 (ROS 의존성 없음).

입력은 base_link 바닥 좌표 점 (x 앞, y 왼쪽) [m]. 구현명세서 6.1 처리 순서 5~9 단계.
차선 곡선은 y = a·x² + b·x + c (np.polyval 순서 [a, b, c]).
"""
from dataclasses import dataclass, field
import math

import cv2
import numpy as np


class LaneParams:
    def __init__(self, **kw):
        self.lane_width = 0.8         # 차선 폭 (테이프 안쪽 간격) [m], 현장 실측으로 교체
        self.x_min = 0.3              # 쓸 점 범위 [m]
        self.x_max = 3.0
        self.y_max = 1.5
        # 5) 형태 필터
        self.grid = 0.05              # BEV 격자 [m]
        self.min_blob_points = 30
        self.min_elongation = 3.0     # 긴 변 / 짧은 변
        self.min_long_side = 0.6      # 또는 긴 변이 이 이상이면 통과 [m]
        self.blob_dilate = 0.15       # 먼 곳 점 사이 빈틈을 잇는 팽창 반경 [m] (덩어리 판단에만 사용)
        # 6) 좌/우 분리
        self.split_x_lo = 0.3         # 직전 중심선이 없을 때 이 x 구간 점들의 y 부호로 판단 [m]
        self.split_x_hi = 1.2
        # 7) RANSAC
        self.ransac_iters = 50
        self.inlier_dist = 0.05       # [m]
        self.min_inlier_ratio = 0.5
        self.min_inliers = 20
        self.max_fit_points = 2000    # 이보다 많으면 무작위로 줄여서 맞춤 (속도)
        # 8) 검증
        self.x_check = 1.0            # 폭·튐 검사 위치 [m]
        self.width_tol = 0.3          # lane_width × (1 ± width_tol)
        self.jump_max = 0.3           # 직전 프레임 대비 허용 변화 [m]
        self.memory_t = 0.3           # 직전 프레임 정보를 믿는 시간 [s]
        # 9) 중심선
        self.x_start = 0.3
        self.ds = 0.1
        for k, v in kw.items():
            if not hasattr(self, k):
                raise ValueError(f'모르는 파라미터: {k}')
            setattr(self, k, v)


@dataclass
class LaneFit:
    coeffs: np.ndarray          # [a, b, c]
    inlier_ratio: float
    x_lo: float                 # inlier x 범위 [m]
    x_hi: float
    n_inliers: int

    def y(self, x):
        return np.polyval(self.coeffs, x)

    def dydx(self, x):
        a, b, _ = self.coeffs
        return 2.0 * a * np.asarray(x, dtype=float) + b


@dataclass
class LaneResult:
    center: np.ndarray                      # (N, 2), 가까운 순, 없으면 (0, 2)
    left_pts: np.ndarray                    # 왼쪽 차선 샘플 (inlier 범위, ds 간격)
    right_pts: np.ndarray
    left: LaneFit = None
    right: LaneFit = None
    n_points: int = 0
    n_blobs: int = 0
    dropped: list = field(default_factory=list)   # 검증에서 버린 이유 (디버그용)


EMPTY = np.zeros((0, 2))


def crop(points, p):
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return EMPTY
    ok = (pts[:, 0] >= p.x_min) & (pts[:, 0] <= p.x_max) & (np.abs(pts[:, 1]) <= p.y_max)
    return pts[ok]


def filter_blobs(points, p):
    """바닥 점을 격자에 그려 덩어리로 나누고, 차선처럼 가늘고 긴 덩어리만 남긴다.

    반환: 남은 덩어리 점 배열들의 리스트.
    먼 곳은 픽셀 간격이 넓어 점 사이가 끊기므로, 덩어리 판단은 blob_dilate만큼 팽창한 이미지로 하고
    모양(길이·가늘기)은 실제 점이 있는 칸으로 잰다.
    """
    pts = crop(points, p)
    if len(pts) == 0:
        return []
    g = p.grid
    ix = np.floor((pts[:, 0] - p.x_min) / g).astype(int)
    iy = np.floor((pts[:, 1] + p.y_max) / g).astype(int)
    nx = int(math.ceil((p.x_max - p.x_min) / g)) + 1
    ny = int(math.ceil(2.0 * p.y_max / g)) + 1
    ix = np.clip(ix, 0, nx - 1)
    iy = np.clip(iy, 0, ny - 1)
    img = np.zeros((ny, nx), np.uint8)
    img[iy, ix] = 255
    r = int(round(p.blob_dilate / g))
    if r > 0:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))
        img = cv2.dilate(img, k)
    n_lab, labels = cv2.connectedComponents(img, connectivity=8)
    pl = labels[iy, ix]
    blobs = []
    for lab in range(1, n_lab):
        sel = pl == lab
        if np.count_nonzero(sel) < p.min_blob_points:
            continue
        cells = np.unique(np.stack([ix[sel], iy[sel]], axis=1), axis=0)
        centers = np.stack([p.x_min + (cells[:, 0] + 0.5) * g, -p.y_max + (cells[:, 1] + 0.5) * g], axis=1)
        (_, _), (w, h), _ = cv2.minAreaRect(centers.astype(np.float32))
        long_side = max(w, h) + g
        short_side = min(w, h) + g
        if long_side / short_side >= p.min_elongation or long_side >= p.min_long_side:
            blobs.append(pts[sel])
    return blobs


def split_left_right(blobs, prev_center, p):
    """덩어리 단위로 왼쪽/오른쪽을 정한다.

    prev_center: 직전 중심선 곡선 계수 [a, b, c] (없으면 None).
    - 있으면: 덩어리 점들이 그 곡선보다 평균적으로 왼쪽(y가 큼)이면 왼쪽 차선.
    - 없으면: x ∈ [split_x_lo, split_x_hi] 점들의 평균 y 부호 (그 구간 점이 적으면 가까운 30% 점).
    """
    left, right = [], []
    for b in blobs:
        if prev_center is not None:
            side = float(np.mean(b[:, 1] - np.polyval(prev_center, b[:, 0])))
        else:
            sel = (b[:, 0] >= p.split_x_lo) & (b[:, 0] <= p.split_x_hi)
            if np.count_nonzero(sel) >= 5:
                side = float(np.mean(b[sel, 1]))
            else:
                k = max(1, int(0.3 * len(b)))
                near = np.argsort(b[:, 0])[:k]
                side = float(np.mean(b[near, 1]))
        (left if side > 0.0 else right).append(b)
    cat = (lambda lst: np.vstack(lst) if lst else EMPTY)
    return cat(left), cat(right)


def _solve_quadratic(xs, ys):
    A = np.stack([xs * xs, xs, np.ones_like(xs)], axis=1)
    return np.linalg.solve(A, ys)


def _lsq_fit(x, y):
    """inlier 최소제곱. x 범위가 좁으면 2차항이 불안정하므로 직선으로 맞춘다."""
    if np.ptp(x) < 0.3:
        b, c = np.polyfit(x, y, 1)
        return np.array([0.0, b, c])
    return np.polyfit(x, y, 2)


def fit_lane(points, p, rng):
    """RANSAC으로 y = a·x² + b·x + c를 맞춘다. 실패하면 None."""
    pts = np.asarray(points, dtype=float).reshape(-1, 2)
    if len(pts) < p.min_inliers:
        return None
    if len(pts) > p.max_fit_points:
        pts = pts[rng.choice(len(pts), p.max_fit_points, replace=False)]
    x, y = pts[:, 0], pts[:, 1]
    n = len(pts)
    best, best_count = None, 0
    for _ in range(p.ransac_iters):
        idx = rng.choice(n, 3, replace=False)
        xs = x[idx]
        if min(abs(xs[0] - xs[1]), abs(xs[1] - xs[2]), abs(xs[0] - xs[2])) < 0.02:
            continue
        try:
            c = _solve_quadratic(xs, y[idx])
        except np.linalg.LinAlgError:
            continue
        inl = np.abs(y - np.polyval(c, x)) < p.inlier_dist
        cnt = int(np.count_nonzero(inl))
        if cnt > best_count:
            best, best_count = inl, cnt
    if best is None or best_count < 3:
        return None
    coeffs = _lsq_fit(x[best], y[best])
    inl = np.abs(y - np.polyval(coeffs, x)) < p.inlier_dist
    cnt = int(np.count_nonzero(inl))
    if cnt < p.min_inliers or cnt / n < p.min_inlier_ratio:
        return None
    coeffs = _lsq_fit(x[inl], y[inl])
    return LaneFit(np.asarray(coeffs, dtype=float), cnt / n, float(x[inl].min()), float(x[inl].max()), cnt)


def validate(left, right, prev, now, p, dropped=None):
    """튐 검사 → 폭 검사. prev: {'left': (y_at_x_check, t) or None, 'right': ...} (갱신됨)."""
    fits = {'left': left, 'right': right}
    for side in ('left', 'right'):
        f, pv = fits[side], prev.get(side)
        if f is None or pv is None:
            continue
        y_prev, t_prev = pv
        if now - t_prev < p.memory_t and abs(float(f.y(p.x_check)) - y_prev) > p.jump_max:
            fits[side] = None
            if dropped is not None:
                dropped.append(f'{side}: 직전 대비 {float(f.y(p.x_check)) - y_prev:+.2f} m 튐')
    lf, rf = fits['left'], fits['right']
    if lf is not None and rf is not None:
        w = float(lf.y(p.x_check) - rf.y(p.x_check))
        lo, hi = p.lane_width * (1.0 - p.width_tol), p.lane_width * (1.0 + p.width_tol)
        if not (lo <= w <= hi):
            worse = 'left' if lf.inlier_ratio < rf.inlier_ratio else 'right'
            fits[worse] = None
            if dropped is not None:
                dropped.append(f'{worse}: 차선 간격 {w:.2f} m (허용 {lo:.2f}~{hi:.2f})')
    for side in ('left', 'right'):
        if fits[side] is not None:
            prev[side] = (float(fits[side].y(p.x_check)), now)
    return fits['left'], fits['right']


def centerline(left, right, p):
    """중심선 점 (N,2), x = x_start부터 ds 간격, 가까운 순. 차선이 없으면 (0,2)."""
    if left is not None and right is not None:
        x_end = min(left.x_hi, right.x_hi)
        xs = np.arange(p.x_start, x_end + 1e-9, p.ds)
        if len(xs) == 0:
            return EMPTY
        return np.stack([xs, 0.5 * (left.y(xs) + right.y(xs))], axis=1)
    f = left if left is not None else right
    if f is None:
        return EMPTY
    xs = np.arange(p.x_start, f.x_hi + 1e-9, p.ds)
    if len(xs) == 0:
        return EMPTY
    pts = np.stack([xs, f.y(xs)], axis=1)
    t = np.stack([np.ones_like(xs), f.dydx(xs)], axis=1)
    t /= np.linalg.norm(t, axis=1, keepdims=True)
    n_left = np.stack([-t[:, 1], t[:, 0]], axis=1)
    sign = -1.0 if f is left else 1.0          # 왼쪽 차선이면 오른쪽(안쪽)으로, 오른쪽 차선이면 왼쪽으로
    return pts + sign * n_left * (p.lane_width / 2.0)


def lane_samples(fit, p):
    """차선 곡선 위 점 (inlier x 범위 안, ds 간격, 가까운 순)."""
    if fit is None:
        return EMPTY
    xs = np.arange(fit.x_lo, fit.x_hi + 1e-9, p.ds)
    if len(xs) == 0:
        return EMPTY
    return np.stack([xs, fit.y(xs)], axis=1)


class LaneDetector:
    """프레임마다 process()를 부른다. 직전 프레임 정보(좌/우 위치, 중심선)를 기억한다."""

    def __init__(self, params=None, seed=0):
        self.p = params or LaneParams()
        self.rng = np.random.default_rng(seed)
        self.prev = {'left': None, 'right': None}
        self.prev_center = None             # (계수, 시각)

    def process(self, ground_points, now):
        p = self.p
        pts = crop(ground_points, p)
        blobs = filter_blobs(pts, p)
        pc = None
        if self.prev_center is not None and now - self.prev_center[1] < p.memory_t:
            pc = self.prev_center[0]
        lp, rp = split_left_right(blobs, pc, p)
        lf = fit_lane(lp, p, self.rng)
        rf = fit_lane(rp, p, self.rng)
        dropped = []
        lf, rf = validate(lf, rf, self.prev, now, p, dropped)
        center = centerline(lf, rf, p)
        if len(center) >= 3:
            self.prev_center = (_lsq_fit(center[:, 0], center[:, 1]), now)
        return LaneResult(center, lane_samples(lf, p), lane_samples(rf, p), lf, rf,
                          len(pts), len(blobs), dropped)
