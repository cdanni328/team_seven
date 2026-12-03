"""SLSQP detours on a saved course, with the original line outside the detour."""
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.spatial import cKDTree

from lap_planner.corridor import corridor_bounds
from lap_planner.optimizer import optimize_offsets
from lap_planner.reference import normals_closed
from lap_planner.speed import curvature_closed, speed_profile
from lap_planner.tracker import PathTracker


def segment_points(path, indices, steps=9):
    """indices에서 다음 점까지의 절선을 steps개로 나눈 점들 (추종기가 실제로 따라가는 선분)."""
    a, b = path[indices], path[(indices + 1) % len(path)]
    fractions = np.linspace(0., 1., steps)
    return (a[:, None] + fractions[None, :, None] * (b - a)[:, None]).reshape(-1, 2)


def handover(src, dst, keep_active):
    """추종기를 바꿀 때 활성 상태와 직전 위치를 넘긴다. keep_active가 아니면 dst는 재진입 조건부터 다시 확인한다."""
    active = bool(keep_active and src.active)
    dst.active = active
    dst.healthy_since = src.healthy_since if active else None
    dst.last_xy = src.last_xy          # 위치 점프 판정이 옛 위치와 비교하지 않게
    if active:
        dst.reason = '정상'


class LocalAvoidance:
    def __init__(self, base, grid, params, lookahead=3.5, leads=(1.5, 1.2, 1.8, 2.2)):
        """lookahead: 경로 앞 이 거리 안의 미지 물체로 회피를 계획한다 [m].
        leads: 회피 경로가 가장 가까운 물체보다 이만큼 앞에서부터 휘기 시작한다 [m], 차례로 시도한다. 물체보다
        훨씬 앞의 코너까지 회피 구간에 넣으면 조향 한계를 넘어 계획이 실패한다 (track_1202 첫 코너 뒤 박스).

        회피 경로가 아직 없어도 가장 가까운 물체가 추종기의 장애물 판정 거리(obstacle_s1)보다 멀면
        원래 경로를 계속 추종하면서 다가갈수록 다시 계획한다."""
        self.base = base
        self.grid = grid
        self.params = params
        self.lookahead = min(lookahead, base.L / 3)
        self.leads = tuple(leads)
        self.commit_distance = min(base.p.obstacle_s1, self.lookahead)
        self.normals = normals_closed(base.P)
        self.corridor = corridor_bounds(base.P, self.normals, grid, params.margin, params.max_corridor)
        self.tree = cKDTree(base.P)
        self.clearance = params.car_half_width + 0.15
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.detour = None
        self.entry_s = self.exit_distance = 0.0
        self.retry_after = 0.0

    def close(self):
        self.executor.shutdown(wait=True, cancel_futures=True)

    def reset(self):
        if self.future is not None:
            self.future.cancel()
            self.future = None
        self.detour = None
        self.retry_after = 0.0

    def update(self, now, xy, scan):
        """Return the selected tracker or None when it is necessary to wait."""
        base = self.base
        _, nearest = self.tree.query(xy)
        station, _, _ = base.project(xy, int(nearest))
        if self.detour is not None:
            progress = (station - self.entry_s + base.L / 2) % base.L - base.L / 2
            if progress >= self.exit_distance:
                detour, self.detour = self.detour, None
                base.idx = None
                # 회피 경로 끝은 원래 경로와 같으므로, 추종 중이고 횡오차가 작으면 재진입 대기 없이 이어 간다.
                _, lateral, _ = base.project(xy, base.nearest(xy))
                handover(detour, base, abs(lateral) < base.p.reengage_lateral)
        if scan is None:
            return None

        points = scan[self.grid.clearance(scan) > base.p.obstacle_known_tol]
        if self.detour is not None:
            return None if self.blocked(self.detour, xy, points) else self.detour

        distance, idx = self.tree.query(points)
        ahead = (base.s[idx] - station) % base.L
        hit = (distance < self.params.margin) & (ahead < self.lookahead)
        if self.future is not None and self.future.done():
            result = self.future.result()
            self.future = None
            self.retry_after = now + 0.3
            if result is not None and np.any(hit):
                path, speeds, entry, exit_distance = result
                candidate = PathTracker(path, speeds, base.p, base.known_clearance, base.steering_lookup)
                _, lateral, _ = candidate.project(xy, candidate.nearest(xy))
                if abs(lateral) < base.p.reengage_lateral and not self.blocked(candidate, xy, points):
                    # 회피 경로는 현재 위치 근처에서 원래 경로와 같으므로 추종 상태를 그대로 넘긴다.
                    handover(base, candidate, True)
                    self.detour, self.entry_s, self.exit_distance = candidate, entry, exit_distance
                    return candidate

        if np.count_nonzero(hit) < base.p.obstacle_min_points:
            return base
        if self.future is None and now >= self.retry_after:
            # Include the sides of the object and the surrounding returns in
            # validation, even when only part of the object intersects the line.
            self.future = self.executor.submit(self.plan, station, points, idx, ahead, hit)
        # 물체가 아직 멀면 원래 경로로 다가가며 다시 계획한다. 가까워지면 추종기 장애물 판정이 어차피 해제한다.
        return base if float(np.min(ahead[hit])) > self.commit_distance else None

    def blocked(self, tracker, xy, points):
        """경로 앞 lookahead 안에 지도 밖 물체가 차 반폭 + obstacle_margin(추종기 장애물 판정과 같은 값)보다
        가까우면 True. 계획 때 요구한 여유(self.clearance)보다 작게 두어, 다가가며 물체가 더 보이는 정도로는
        회피 경로를 버리지 않는다 (0.25로 두면 0.30으로 만든 경로가 잡음만으로 막힘 판정됐다)."""
        if not len(points):
            return False
        station, _, _ = tracker.project(xy, tracker.nearest(xy))
        samples = np.array([tracker.point_at(station + d) for d in np.arange(0., self.lookahead, 0.05)])
        limit = tracker.p.car_half_width + tracker.p.obstacle_margin
        return bool(np.any(cKDTree(points).query(samples)[0] < limit))

    def plan(self, station, points, indices, ahead, hit):
        """회피 경로 → (경로, 속도, 진입 위치, 회피 구간 길이) 또는 None.
        회피를 시작할 위치(가장 가까운 물체 앞 lead)를 self.leads 순서로 바꿔 가며, 처음 성공한 lead에서
        왼쪽·오른쪽 중 곡률 비용이 작은 경로를 고른다. 앞에 코너가 있으면 짧은 lead, 통로가 좁으면 긴 lead가
        필요해 한 값으로는 track_1202의 두 박스를 모두 통과하지 못했다 (B': 1.2~1.8 m, 위 왼쪽: ≥1.8 m)."""
        base = self.base
        distance = (base.s - station) % base.L
        end = min(float(ahead[hit].max()) + 1.8, base.L * 0.45)
        # Project observed spans to lateral bounds of the Frenet corridor.
        planning_clearance = self.clearance + 0.04   # successive scan positions can shift by one cell
        longitudinal_pad = planning_clearance + 0.13
        nearby = (ahead >= max(0., ahead[hit].min() - 0.35)) & (ahead <= ahead[hit].max() + 0.35)
        nearby &= np.linalg.norm(points - base.P[indices], axis=1) < 0.65
        obs_idx = indices[nearby]
        obs_d = np.sum((points[nearby] - base.P[obs_idx]) * self.normals[obs_idx], axis=1)
        covered = np.abs(distance[:, None] - ahead[nearby]) <= longitudinal_pad
        need_lo = np.max(np.where(covered, obs_d + planning_clearance, -np.inf), axis=1)
        need_hi = np.min(np.where(covered, obs_d - planning_clearance, np.inf), axis=1)
        obstacles = cKDTree(points)
        # Include two unchanged neighbours on either side for the second
        # differences at the joins, without building a whole-lap Hessian.
        span = (distance <= end + 2 * base.ds_mean) | (distance >= base.L - 2 * base.ds_mean)
        window = np.flatnonzero(span)
        window = window[np.argsort((distance[window] + base.L / 2) % base.L)]
        region = np.flatnonzero((distance <= end + base.ds_mean) | (distance >= base.L - base.ds_mean))
        tried = set()
        for lead in self.leads:
            start = max(0.23, float(ahead[hit].min()) - lead)
            if round(start, 2) in tried:
                continue
            tried.add(round(start, 2))
            movable = (distance >= start) & (distance <= end - 0.23)
            corridor_min = np.where(movable, self.corridor['lo'], 0.)
            corridor_max = np.where(movable, self.corridor['hi'], 0.)
            candidates = []
            for side in (1, -1):
                lo, hi = corridor_min.copy(), corridor_max.copy()
                if side == 1:
                    lo = np.maximum(lo, need_lo)
                else:
                    hi = np.minimum(hi, need_hi)
                if np.any(lo > hi):
                    continue
                local, info = optimize_offsets(base.P[window], self.normals[window], lo[window], hi[window],
                                               w_dev=0.0001, maxiter=140, timeout=0.15)
                offsets = np.zeros(len(base.P))
                offsets[window] = local
                if not info['success']:
                    continue
                path = base.P + offsets[:, None] * self.normals
                moved = np.abs(offsets) > 1e-6
                if not np.any(moved):
                    continue
                # 조향 한계와 벽 여유는 바뀐 점과 원래 경로와의 이음매(양옆 한 점)만 본다. 바뀌지 않은 원래 경로는
                # 경로 생성 때 이미 검증했고, 좁은 곳에서는 margin보다 가깝게 허용되어 있어(track_1202 첫 코너
                # 0.232 m) 함께 보면 그 앞의 물체는 어떤 회피 경로로도 통과하지 못한다.
                joined = np.flatnonzero(moved | np.roll(moved, 1) | np.roll(moved, -1))
                kappa = curvature_closed(path)
                if np.max(np.abs(kappa[joined])) > np.tan(self.params.max_steer) / self.params.wheelbase:
                    continue
                if (np.min(self.grid.clearance(segment_points(path, joined))) < self.params.margin
                        or np.min(obstacles.query(segment_points(path, region))[0]) < self.clearance):
                    continue
                ds = np.linalg.norm(np.roll(path, -1, axis=0) - path, axis=1)
                speeds, _ = speed_profile(path, ds, float(base.v.max()), self.params.a_lat,
                                          self.params.a_acc, self.params.a_dec, 0., limits=base.v)
                candidates.append((info['J'], path, speeds))
            if candidates:
                _, path, speeds = min(candidates, key=lambda candidate: candidate[0])
                return path, speeds, station, end
        return None
