"""Reconstruct a simulation world from a saved course in its map coordinates."""
import math

import numpy as np

from lap_planner.course_archive import load_course


class MappedTrack:
    def __init__(self, filename):
        course, self.path, _ = load_course(filename, 'map')
        info = course.grid.info
        self.res = float(info.resolution)
        self.origin = np.array([info.origin.position.x, info.origin.position.y])
        observed = np.zeros((info.height, info.width), dtype=bool)
        hits = np.asarray(course.lidar_xy).reshape(-1, 2)
        x, y = np.floor((hits - self.origin) / self.res).astype(int).T
        valid = (x >= 0) & (x < info.width) & (y >= 0) & (y < info.height)
        observed[y[valid], x[valid]] = True
        # A camera-only occupied cell is tape on the floor. A physical wall must
        # also have a return in the separately recorded LiDAR layer.
        self.grid = (np.asarray(course.grid.data).reshape(observed.shape) >= 65) & observed
        self.segment = np.roll(self.path, -1, axis=0) - self.path
        self.length = np.linalg.norm(self.segment, axis=1)
        self.station = np.r_[0., np.cumsum(self.length)]
        self.L = self.station[-1]
        self.unit = self.segment / self.length[:, None]
        p = course.reference.poses[0].pose
        self.start_pose = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))

        # Use independent left/right widths at each waypoint. Median-filter the
        # accumulated hits in each station bin, leaving unobserved sections empty.
        lanes = np.asarray(course.lane_xy, dtype=float).reshape(-1, 2)
        # One representative per map cell avoids counting the same tape sample
        # repeatedly and bounds projection work when the survey has many laps.
        _, keep = np.unique(np.floor((lanes - self.origin) / self.res), axis=0, return_index=True)
        lanes = lanes[keep]
        s, d = self.project(lanes[:, 0], lanes[:, 1])
        bins = self.index(s)
        self.bounds = np.full((2, len(self.path)), np.nan)
        self.lane_world = []
        for side, sign in enumerate((1, -1)):
            valid = d * sign > 0
            for i in np.unique(bins[valid]):
                self.bounds[side, i] = np.median(d[valid & (bins == i)])
            self.lane_world.append(lanes[valid])
        both = np.isfinite(self.bounds).all(axis=0)
        normal = np.column_stack((-self.unit[:, 1], self.unit[:, 0]))
        self.lane_world.append(self.path[both] + self.bounds[:, both].mean(axis=0)[:, None] * normal[both])

    def index(self, s):
        return np.searchsorted(self.station, np.asarray(s) % self.L, side='right') - 1

    def project(self, x, y):
        points = np.stack(np.broadcast_arrays(x, y), axis=-1)
        delta = points[..., None, :] - self.path
        along = np.clip((delta * self.unit).sum(axis=-1), 0., self.length)
        residual = delta - along[..., None] * self.unit
        idx = (residual ** 2).sum(axis=-1).argmin(axis=-1)
        offset = points - self.path[idx]
        unit = self.unit[idx]
        return ((self.station[idx] + np.clip((offset * unit).sum(axis=-1), 0., self.length[idx])) % self.L,
                unit[..., 0] * offset[..., 1] - unit[..., 1] * offset[..., 0])

    def offset_point(self, s, d):
        i = self.index(s)
        ux, uy = self.unit[i]
        x, y = self.path[i] + (s % self.L - self.station[i]) * self.unit[i]
        return x - d * uy, y + d * ux, math.atan2(uy, ux)

    def crosses_lane(self, s, d, margin):
        left, right = self.bounds[:, self.index(s)]
        return (d + margin > left) | (d - margin < right)

    def occupancy(self):
        return self.grid, *self.origin, self.res
