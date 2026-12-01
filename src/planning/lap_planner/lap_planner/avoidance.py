"""SLSQP detours on a saved course, with the original line outside the detour."""
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.spatial import cKDTree

from lap_planner.corridor import corridor_bounds
from lap_planner.optimizer import optimize_offsets
from lap_planner.reference import normals_closed
from lap_planner.speed import curvature_closed, speed_profile
from lap_planner.tracker import PathTracker


class LocalAvoidance:
    def __init__(self, base, grid, params, lookahead=3.5):
        self.base = base
        self.grid = grid
        self.params = params
        self.lookahead = min(lookahead, base.L / 3)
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
                self.detour = None
                base.idx = None
                base.active = False
                base.healthy_since = None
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
                    self.detour, self.entry_s, self.exit_distance = candidate, entry, exit_distance
                    return candidate

        if np.count_nonzero(hit) < base.p.obstacle_min_points:
            return base
        if self.future is None and now >= self.retry_after:
            # Include the sides of the object and the surrounding returns in
            # validation, even when only part of the object intersects the line.
            self.future = self.executor.submit(self.plan, station, points, idx, ahead, hit)
        return None

    def blocked(self, tracker, xy, points):
        if not len(points):
            return False
        station, _, _ = tracker.project(xy, tracker.nearest(xy))
        samples = np.array([tracker.point_at(station + d) for d in np.arange(0., self.lookahead, 0.05)])
        return bool(np.any(cKDTree(points).query(samples)[0] < self.params.margin))

    def plan(self, station, points, indices, ahead, hit):
        base = self.base
        distance = (base.s - station) % base.L
        end = min(float(ahead[hit].max()) + 1.8, base.L * 0.45)
        movable = (distance >= 0.23) & (distance <= end - 0.23)
        # Project observed spans to lateral bounds of the Frenet corridor.
        planning_clearance = self.clearance + 0.04   # successive scan positions can shift by one cell
        longitudinal_pad = planning_clearance + 0.13
        nearby = (ahead >= max(0., ahead[hit].min() - 0.35)) & (ahead <= ahead[hit].max() + 0.35)
        nearby &= np.linalg.norm(points - base.P[indices], axis=1) < 0.65
        obs_idx = indices[nearby]
        obs_d = np.sum((points[nearby] - base.P[obs_idx]) * self.normals[obs_idx], axis=1)
        covered = np.abs(distance[:, None] - ahead[nearby]) <= longitudinal_pad
        corridor_min = np.where(movable, self.corridor['lo'], 0.)
        corridor_max = np.where(movable, self.corridor['hi'], 0.)
        obstacles = cKDTree(points)
        candidates = []
        for side in (1, -1):
            lo, hi = corridor_min.copy(), corridor_max.copy()
            if side == 1:
                lo = np.maximum(lo, np.max(np.where(covered, obs_d + planning_clearance, -np.inf), axis=1))
            else:
                hi = np.minimum(hi, np.min(np.where(covered, obs_d - planning_clearance, np.inf), axis=1))
            if np.any(lo > hi):
                continue
            # Include two unchanged neighbours on either side for the second
            # differences at the joins, without building a whole-lap Hessian.
            span = (distance <= end + 2 * base.ds_mean) | (distance >= base.L - 2 * base.ds_mean)
            window = np.flatnonzero(span)
            window = window[np.argsort((distance[window] + base.L / 2) % base.L)]
            local, info = optimize_offsets(base.P[window], self.normals[window], lo[window], hi[window],
                                           w_dev=0.0001, maxiter=140, timeout=0.15)
            offsets = np.zeros(len(base.P))
            offsets[window] = local
            if not info['success']:
                continue
            path = base.P + offsets[:, None] * self.normals
            kappa = curvature_closed(path)
            region = (distance <= end + base.ds_mean) | (distance >= base.L - base.ds_mean)
            if np.max(np.abs(kappa[region])) > np.tan(self.params.max_steer) / self.params.wheelbase:
                continue
            # Validate the segments the controller actually follows, including
            # both joins to the unchanged global route.
            changed = np.flatnonzero(region)
            fractions = np.linspace(0., 1., 9)
            a, b = path[changed], path[(changed + 1) % len(path)]
            dense = (a[:, None] + fractions[None, :, None] * (b - a)[:, None]).reshape(-1, 2)
            if (np.min(self.grid.clearance(dense)) < self.params.margin
                    or np.min(obstacles.query(dense)[0]) < self.clearance):
                continue
            ds = np.linalg.norm(np.roll(path, -1, axis=0) - path, axis=1)
            speeds, _ = speed_profile(path, ds, float(base.v.max()), self.params.a_lat,
                                      self.params.a_acc, self.params.a_dec, 0., limits=base.v)
            candidates.append((info['J'], path, speeds))
        if candidates:
            _, path, speeds = min(candidates, key=lambda candidate: candidate[0])
            return path, speeds, station, end
        return None
