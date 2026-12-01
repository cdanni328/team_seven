import numpy as np
from scipy.spatial import cKDTree

from lap_planner.avoidance import LocalAvoidance
from lap_planner.build import BuildParams
from lap_planner.corridor import GridMap
from lap_planner.tracker import PathTracker


def test_sqp_detour_rejoins_and_rejects_blocked_corridor():
    resolution = 0.05
    x, y = np.meshgrid(-6 + (np.arange(240) + 0.5) * resolution,
                       -6 + (np.arange(240) + 0.5) * resolution)
    radii = np.hypot(x, y)
    angles = np.linspace(0, 2 * np.pi, 252, endpoint=False)
    route = np.column_stack((4 * np.cos(angles), 4 * np.sin(angles)))
    base = PathTracker(route, np.full(len(route), 1.5))
    center = base.point_at(4.)
    points = center + np.array([[u, v] for u in np.linspace(-0.10, 0.10, 8) for v in (-0.10, 0.10)])
    for width in (1., 0.35):
        grid = GridMap((abs(radii - 4.) > width) * 100, resolution, -6., -6.)
        planner = LocalAvoidance(base, grid, BuildParams())
        distance, indices = planner.tree.query(points)
        ahead = (base.s[indices] - 1.) % base.L
        result = planner.plan(1., points, indices, ahead, distance < 0.25)
        planner.close()
        if width == 1.:
            assert result is not None
            path, speeds, entry, exit_distance = result
            np.testing.assert_allclose(path[(base.s < 1.) | (base.s > 7.)],
                                       route[(base.s < 1.) | (base.s > 7.)])
            assert np.min(cKDTree(points).query(path)[0]) >= 0.30
            assert max(speeds) <= 1.5
            planner.detour = PathTracker(path, speeds)
            planner.entry_s, planner.exit_distance = entry, exit_distance
            base.idx = 0
            assert planner.update(0., base.point_at(entry + exit_distance + 0.2),
                                  np.empty((0, 2))) is base
            assert planner.detour is None
        else:
            assert result is None
