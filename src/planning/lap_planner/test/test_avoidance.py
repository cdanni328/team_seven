import numpy as np
import pytest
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
                                  np.empty((0, 2))) == (base, 'clear')
            assert planner.detour is None
        else:
            assert result is None


def _circle_planner(width=1., speed=1.5, **avoidance):
    resolution = 0.05
    x, y = np.meshgrid(-6 + (np.arange(240) + 0.5) * resolution,
                       -6 + (np.arange(240) + 0.5) * resolution)
    grid = GridMap((abs(np.hypot(x, y) - 4.) > width) * 100, resolution, -6., -6.)
    angles = np.linspace(0, 2 * np.pi, 252, endpoint=False)
    base = PathTracker(np.column_stack((4 * np.cos(angles), 4 * np.sin(angles))), np.full(252, speed))
    return base, LocalAvoidance(base, grid, BuildParams(), **avoidance)


def _box(center):
    return center + np.array([[u, v] for u in np.linspace(-0.10, 0.10, 8) for v in (-0.10, 0.10)])


@pytest.mark.parametrize(('speed', 'detour_speed'), [(1.5, 1.2), (2.5, 2.0)])
def test_blocked_route_reports_distance_and_plans_speed_limited_detour(speed, detour_speed):
    base, planner = _circle_planner(speed=speed, detour_speed_ratio=0.8)
    xy = base.point_at(0.)
    try:
        # 회피 경로가 아직 없으면 원래 경로를 따라가며 막힌 곳까지 거리와 물체 끝을 알려 주고 계획을 시작한다.
        follow, status = planner.update(0., xy, _box(base.point_at(3.0)))
        assert follow is base and status == 'blocked' and planner.future is not None
        assert 2.7 < planner.block_distance < 3.0 and 3.0 < planner.obstacle_end_s < 3.3
        planner.future.result()
        planner.retry_after = 0.
        follow, status = planner.update(0.5, xy, _box(base.point_at(3.0)))
        assert status == 'detour' and follow is planner.detour
        moved = np.linalg.norm(follow.P - base.P, axis=1) > 1e-6
        assert planner.detour_speed == pytest.approx(detour_speed)
        assert moved.any() and max(follow.v[moved]) <= detour_speed + 1e-9
        assert max(follow.v) > detour_speed
    finally:
        planner.close()


def test_detour_starts_near_obstacle_not_at_vehicle():
    base, planner = _circle_planner()
    try:
        points = _box(base.point_at(3.2))
        distance, indices = planner.tree.query(points)
        ahead = base.s[indices] % base.L
        path, *_ = planner.plan(0., points, indices, ahead, distance < 0.25)
        moved = np.linalg.norm(path - base.P, axis=1) > 1e-6
        # 가장 가까운 물체(약 3.1 m)보다 가장 긴 lead 앞에서부터만 움직인다 (차 바로 앞은 그대로).
        assert base.s[moved].min() >= 3.1 - max(planner.leads) - 0.1
    finally:
        planner.close()


def test_route_switches_keep_tracking_state():
    base, planner = _circle_planner()
    try:
        base.active, base.healthy_since, base.last_xy = True, 1.0, (4.0, 0.0)
        points = _box(base.point_at(3.0))
        xy = base.point_at(0.)
        planner.update(0., xy, points)
        planner.future.result()
        planner.retry_after = 0.
        detour, status = planner.update(0.5, xy, points)
        assert status == 'detour' and detour is planner.detour and detour is not base
        assert detour.active and detour.healthy_since == 1.0      # 적용할 때 재진입 대기 없음
        exit_xy = base.point_at(planner.entry_s + planner.exit_distance + 0.2)
        detour.last_xy = tuple(exit_xy)
        assert planner.update(5., exit_xy, np.empty((0, 2))) == (base, 'clear')
        assert base.active and base.last_xy == tuple(exit_xy)     # 복귀할 때도 이어 간다
    finally:
        planner.close()


def test_narrow_unchanged_route_before_obstacle_does_not_block_detour():
    # 차와 물체 사이의 원래 경로가 margin(0.25)보다 벽에 가까워도(경로 생성이 좁은 곳에서 허용) 회피는 가능해야 한다.
    resolution = 0.05
    x, y = np.meshgrid(-6 + (np.arange(240) + 0.5) * resolution,
                       -6 + (np.arange(240) + 0.5) * resolution)
    radii, theta = np.hypot(x, y), np.arctan2(y, x)
    walls = abs(radii - 4.) > 1.
    walls |= (abs(radii - 4.2) < 0.03) & (theta > 0.15) & (theta < 0.30)    # s 0.6~1.2 m에 0.2 m 옆 벽
    angles = np.linspace(0, 2 * np.pi, 252, endpoint=False)
    base = PathTracker(np.column_stack((4 * np.cos(angles), 4 * np.sin(angles))), np.full(252, 1.5))
    grid = GridMap(walls * 100, resolution, -6., -6.)
    assert grid.clearance(base.point_at(0.9)[None])[0] < 0.25
    planner = LocalAvoidance(base, grid, BuildParams())
    try:
        points = _box(base.point_at(3.2))
        distance, indices = planner.tree.query(points)
        result = planner.plan(0., points, indices, base.s[indices] % base.L, distance < 0.25)
        assert result is not None
        np.testing.assert_allclose(result[0][base.s < 1.3], base.P[base.s < 1.3])
    finally:
        planner.close()


def test_premapped_margins_pass_box_centred_in_narrowest_track():
    # 대회 최소 트랙 폭 1.15 m 한가운데 박스(0.28 x 0.20 m, 긴 변이 진행 방향) → 양옆 틈 0.475 m. 기본 여유(필요 틈 약 0.59 m)로는 막히고,
    # premapped 여유(박스 쪽 반폭 + 0.10 + 계획 여유 0.02, 벽 쪽 반폭 + 0.05 → 약 0.47 m)로는 회피 경로가 나와야 한다.
    resolution = 0.05
    x, y = np.meshgrid(-6 + (np.arange(240) + 0.5) * resolution,
                       -6 + (np.arange(240) + 0.5) * resolution)
    walls = (abs(np.hypot(x, y) - 4.) > 0.575) * 100
    grid = GridMap(walls, resolution, -6., -6.)
    flat = GridMap(walls, resolution, -6., -6., inflate_cells=0)      # premapped: detour_map_inflate 0
    angles = np.linspace(0, 2 * np.pi, 252, endpoint=False)
    base = PathTracker(np.column_stack((4 * np.cos(angles), 4 * np.sin(angles))), np.full(252, 1.5))
    results = {}
    base.known_clearance = grid.clearance
    for name, g, kw in (('default', grid, {}),
                        ('premapped', flat, dict(obstacle_margin=0.10, wall_margin=0.05, cell_pad=0.02,
                                                 block_margin=0.02, obstacle_depth=0.30))):
        planner = LocalAvoidance(base, g, BuildParams(), **kw)
        try:
            c = base.point_at(3.2)
            t = base.point_at(3.3) - base.point_at(3.1)
            t /= np.linalg.norm(t)
            n = np.array([-t[1], t[0]])
            whole = np.array([c + u * t + v * n for u in np.linspace(-0.14, 0.14, 15)
                              for v in np.linspace(-0.10, 0.10, 11)])
            points = np.array([c - 0.14 * t + v * n for v in np.linspace(-0.10, 0.10, 9)])   # 다가갈 때 보이는 앞면만
            distance, indices = planner.tree.query(points)
            results[name] = planner.plan(0., points, indices, base.s[indices] % base.L, distance < 0.25)
            if results[name] is not None:
                path = results[name][0]
                dense = np.vstack([path + f * (np.roll(path, -1, axis=0) - path) for f in np.linspace(0, 1, 5)])
                # 보이지 않던 뒷부분까지 포함한 박스 전체와도 막힘 기준보다 멀어야 한다
                assert np.min(cKDTree(whole).query(dense)[0]) > planner.block_limit
        finally:
            planner.close()
    assert results['default'] is None
    assert results['premapped'] is not None


def test_zigzag_boxes_are_passed_on_different_sides():
    # 오른쪽 박스(경로 오른쪽) 뒤 3 m에 왼쪽 박스: 한쪽으로만 피하면 통로 폭이 모자라고, 박스마다 다른 쪽으로 피해야 한다.
    resolution = 0.05
    x, y = np.meshgrid(-6 + (np.arange(240) + 0.5) * resolution,
                       -6 + (np.arange(240) + 0.5) * resolution)
    walls = (abs(np.hypot(x, y) - 4.) > 0.65) * 100
    angles = np.linspace(0, 2 * np.pi, 252, endpoint=False)
    base = PathTracker(np.column_stack((4 * np.cos(angles), 4 * np.sin(angles))), np.full(252, 1.5))
    grid = GridMap(walls, resolution, -6., -6.)
    base.known_clearance = grid.clearance
    planner = LocalAvoidance(base, GridMap(walls, resolution, -6., -6., inflate_cells=0), BuildParams(),
                             lookahead=6.0, obstacle_margin=0.10, wall_margin=0.05, cell_pad=0.02,
                             obstacle_depth=0.30, rejoin_distance=2.5)
    try:
        def box(s, lateral):
            c = base.point_at(s)
            t = base.point_at(s + 0.1) - base.point_at(s - 0.1)
            t /= np.linalg.norm(t)
            n = np.array([-t[1], t[0]])
            return np.array([c + u * t + (lateral + v) * n for u in np.linspace(-0.14, 0.14, 6)
                             for v in np.linspace(-0.10, 0.10, 5)])
        points = np.vstack((box(2.0, -0.15), box(5.0, +0.15)))
        distance, indices = planner.tree.query(points)
        ahead = base.s[indices] % base.L
        result = planner.plan(0., points, indices, ahead, distance < 0.25)
        assert result is not None, planner.last_failure
        path = result[0]
        lateral = np.sum((path - base.P) * planner.normals, axis=1)
        assert lateral[np.argmin(abs(base.s - 2.0))] > 0.1        # 첫 박스는 왼쪽으로
        assert lateral[np.argmin(abs(base.s - 5.0))] < -0.1       # 둘째 박스는 오른쪽으로
        planner.cluster_gap = 100.0                               # 한 묶음으로 보면(예전 방식) 불가
        assert planner.plan(0., points, indices, ahead, distance < 0.25) is None
    finally:
        planner.close()
