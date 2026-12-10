"""lap_planner 로직 단위 테스트 + 합성 시나리오 (구현명세서 7.2)."""
import math
import os
import sys
import time

import numpy as np
import pytest
from scipy.optimize import lsq_linear

sys.path.insert(0, os.path.dirname(__file__))
import synthetic as syn  # noqa: E402

from lap_planner.build import BuildError, BuildParams, build_repeat_path  # noqa: E402
from lap_planner.corridor import GridMap, corridor_bounds, fix_reference  # noqa: E402
from lap_planner.fsm import BUILD, FAILED, RECORD, RECORD_ONLY, REPEAT, LapFSM  # noqa: E402
from lap_planner.optimizer import curvature_cost, optimize_offsets  # noqa: E402
from lap_planner.recorder import LapRecorder  # noqa: E402
from lap_planner.reference import (close_loop, lap_from_graph, normals_closed, resample_closed,  # noqa: E402
                                   smooth_closed)
from lap_planner.speed import curvature_closed, speed_profile  # noqa: E402
from lap_planner.steering_lookup import SteeringLookup  # noqa: E402
from lap_planner.tracker import PathTracker, TrackerParams, lane_check  # noqa: E402

MARGIN = 0.25


@pytest.fixture(scope='module')
def grid():
    data, res, ox, oy = syn.make_grid()
    return GridMap(data, res, ox, oy)


@pytest.fixture(scope='module')
def driven():
    return syn.driven_path()


def recorded_lap(driven):
    pts, hd, _ = driven
    rec = LapRecorder(0.05, 15.0, 1.0)
    rec.start(pts[0, 0], pts[0, 1], hd[0], 0.0)
    done_at = []
    for k in range(1, len(pts)):
        if rec.update(pts[k, 0], pts[k, 1], hd[k], k * 0.05):
            done_at.append(k)
    return rec, done_at


def reference_setup(grid, driven):
    rec, _ = recorded_lap(driven)
    ref = close_loop(rec.lap_xy(1), rec.p0, 2.0, 1.5)
    ref, ds = resample_closed(ref, 0.2)
    ref = smooth_closed(ref, 0.6, ds)
    n = normals_closed(ref)
    ref, _ = fix_reference(ref, n, grid, 0.3)
    n = normals_closed(ref)
    return ref, n


# ------------------------------------------------------------------ recorder
def test_recorder_detects_gate_exactly_once(driven):
    rec, done_at = recorded_lap(driven)
    assert len(done_at) == 1 and rec.laps == 1
    lap = rec.lap_xy(1)
    assert np.hypot(*(lap[-1] - rec.p0)) < 0.5            # 출발선 근처에서 끝남
    length = np.sum(np.hypot(*np.diff(lap, axis=0).T))
    assert abs(length - syn.L) < 1.5


def test_recorder_does_not_count_localization_reset_as_travel():
    rec = LapRecorder()
    rec.start(0., 0., 0., 0.)
    rec.update(-0.2, 0., 0., 1.)
    rec.reposition(20., 0.)
    assert not rec.update(20.1, 0., 0., 2.)
    assert rec.laps == 0
    assert rec.total_dist == pytest.approx(0.3)


def test_recorder_counts_second_lap(driven):
    pts, hd, _ = driven
    rec = LapRecorder(0.05, 15.0, 1.0)
    rec.start(pts[0, 0], pts[0, 1], hd[0], 0.0)
    laps = 0
    for _ in range(2):
        for k in range(1, len(pts)):
            laps += rec.update(pts[k, 0], pts[k, 1], hd[k], 0.0)
    assert laps == 2 and rec.laps == 2


def test_recorder_no_false_lap_when_backing_up_at_start():
    rec = LapRecorder(0.05, 15.0, 1.0)
    rec.start(0.0, 0.0, 0.0, 0.0)
    for x in np.concatenate([np.linspace(0.0, -0.3, 10), np.linspace(-0.3, 1.0, 30)]):
        assert not rec.update(x, 0.0, 0.0, 0.0)
    assert rec.laps == 0


def test_recorder_ignores_crossing_far_from_gate():
    rec = LapRecorder(0.05, 1.0, 1.0)
    rec.start(0.0, 0.0, 0.0, 0.0)
    path = [(-1.0, 3.0 + 0.1 * k) for k in range(0)] + [(x, 3.0) for x in np.linspace(-2, 2, 50)]
    rec.dist_since_gate = 100.0
    rec._s_prev = -1.0
    assert not any(rec.update(x, y, 0.0, 0.0) for x, y in path)   # 횡거리 3 m → 바퀴 아님


# ------------------------------------------------------------------ reference
def test_close_loop_seam_and_closed(driven):
    rec, _ = recorded_lap(driven)
    raw = close_loop(rec.lap_xy(1), rec.p0, 2.0, 1.5, drop_last=False)
    assert np.hypot(*(raw[-1] - raw[0])) < 0.01           # 이음매 섞은 뒤 끝점 = 시작점
    closed = close_loop(rec.lap_xy(1), rec.p0, 2.0, 1.5)
    gaps = np.hypot(*np.diff(np.vstack([closed, closed[:1]]), axis=0).T)
    assert gaps.max() < 0.12                              # 끊긴 곳 없음 (기록 간격 0.05 m 수준)


def test_lap_from_graph_cuts_at_return_to_start(driven):
    pts, _, _ = driven
    nodes = pts[::8]                                     # 그래프 노드처럼 0.4 m 간격, 출발선을 조금 지난 곳까지
    nodes = np.vstack([nodes, nodes[1:20]])              # 출발선을 지나 더 간 노드
    lap = lap_from_graph(nodes, nodes[0], 15.0)
    assert lap is not None
    assert np.hypot(*(lap[-1] - nodes[0])) < 0.5          # 출발점 근처에서 끊김
    length = np.sum(np.hypot(*np.diff(lap, axis=0).T))
    assert abs(length - syn.L) < 1.5


def test_lap_from_graph_none_before_lap_done(driven):
    pts, _, _ = driven
    assert lap_from_graph(pts[:200:8], pts[0], 15.0) is None    # 10 m만 감
    assert lap_from_graph(pts[:5], pts[0], 15.0) is None


def test_resample_uniform():
    th = np.linspace(0, 2 * np.pi, 37)[:-1]
    pts = np.stack([np.cos(th), np.sin(th)], axis=1)
    r, ds = resample_closed(pts, 0.1)
    gaps = np.hypot(*np.diff(np.vstack([r, r[:1]]), axis=0).T)
    assert np.allclose(gaps, gaps.mean(), rtol=0.05) and abs(ds - 0.1) < 0.01


# ------------------------------------------------------------------ corridor
def test_corridor_width_on_straight(grid):
    ss = np.linspace(-2.0, 2.0, 21)                      # 아래 직선 중앙부 (박스 없음)
    ref = np.stack([ss, np.full_like(ss, -syn.R)], axis=1)
    n = np.tile([0.0, 1.0], (len(ss), 1))
    cor = corridor_bounds(ref, n, grid, MARGIN)
    # 벽은 중심선에서 0.8 m, 장애물 1칸(0.05 m) 팽창 → 측정값 0.75~0.775 (명세서 기준 0.8 ± 0.05의 경계).
    # 0.75 - 0.8 이 부동소수점으로 0.0500000004가 되므로 1e-9 여유.
    assert np.all(np.abs(cor['w_left'] - 0.8) <= 0.05 + 1e-9), cor['w_left']
    assert np.all(np.abs(cor['w_right'] - 0.8) <= 0.05 + 1e-9), cor['w_right']
    assert not cor['fixed'].any()
    assert np.all(cor['hi'] <= cor['w_left'] - MARGIN + 1e-9)
    assert np.all(cor['lo'] >= -(cor['w_right'] - MARGIN) - 1e-9)


def test_corridor_bounds_avoid_box_diagonally(grid, driven):
    ref, n = reference_setup(grid, driven)
    cor = corridor_bounds(ref, n, grid, MARGIN)
    # 경계 안 어느 점이든 실제 박스·벽에서 margin(팽창 1칸 고려 전) 이상 떨어져야 함
    for frac in (0.0, 0.5, 1.0):
        d = cor['lo'] + frac * (cor['hi'] - cor['lo'])
        d[cor['fixed']] = 0.0
        p = ref + d[:, None] * n
        free = ~cor['fixed']
        assert np.min(syn.dist_to_boxes(p[free])) >= MARGIN - 0.02
        wall = syn.HALF_W - syn.dist_to_centerline(p[free, 0], p[free, 1])
        assert np.min(wall) >= MARGIN - 0.02


def test_gridmap_clearance_and_obstacle(grid):
    assert grid.is_obstacle(np.array([[0.0, -2.5 - 0.85]]))[0]      # 벽
    assert not grid.is_obstacle(np.array([[0.0, -2.5]]))[0]
    c = grid.clearance(np.array([[0.0, -2.5]]))[0]
    assert 0.7 <= c <= 0.8                                            # 벽까지 0.8, 팽창 1칸
    assert grid.clearance(np.array([[100.0, 100.0]]))[0] == 0.0      # 격자 밖


# ------------------------------------------------------------------ optimizer
def lsq_reference_solution(ref, n, lo, hi, w_dev):
    N = len(ref)
    D = np.zeros((N, N))
    for i in range(N):
        D[i, (i - 1) % N] += 1.0
        D[i, i] -= 2.0
        D[i, (i + 1) % N] += 1.0
    A = np.vstack([D * n[:, 0][None, :], D * n[:, 1][None, :], math.sqrt(w_dev) * np.eye(N)])
    b = np.concatenate([-D @ ref[:, 0], -D @ ref[:, 1], np.zeros(N)])
    lb, ub = lo.copy(), hi.copy()
    eq = ub - lb < 1e-9
    ub[eq] = lb[eq] + 1e-9
    return lsq_linear(A, b, bounds=(lb, ub), method='bvls', tol=1e-12).x


def test_optimizer_bounds_curvature_lsq_and_time(grid, driven):
    ref, n = reference_setup(grid, driven)
    assert 150 <= len(ref) <= 170                        # N ≈ 160
    cor = corridor_bounds(ref, n, grid, MARGIN)
    t0 = time.monotonic()
    d, info = optimize_offsets(ref, n, cor['lo'], cor['hi'], 1e-3, 200, 1e-6, 3.0)
    elapsed = time.monotonic() - t0
    assert info['success'], info['message']
    assert np.all(d >= cor['lo'] - 1e-9) and np.all(d <= cor['hi'] + 1e-9)
    c_ref = curvature_cost(ref)
    c_opt = curvature_cost(ref + d[:, None] * n)
    assert c_opt <= 0.7 * c_ref, (c_ref, c_opt)
    d_lsq = lsq_reference_solution(ref, n, cor['lo'], cor['hi'], 1e-3)
    assert np.max(np.abs(d - d_lsq)) < 0.02, np.max(np.abs(d - d_lsq))
    assert elapsed < 0.5, elapsed


def test_optimizer_fixed_points_stay():
    th = np.linspace(0, 2 * np.pi, 41)[:-1]
    ref = np.stack([np.cos(th) * 3, np.sin(th) * 2], axis=1)
    n = normals_closed(ref)
    lo, hi = np.full(40, -0.3), np.full(40, 0.3)
    lo[5] = hi[5] = 0.0
    d, info = optimize_offsets(ref, n, lo, hi)
    assert info['success'] and d[5] == 0.0


# ------------------------------------------------------------------ build (합성 트랙 전체)
def test_build_synthetic_track_clearance(grid, driven):
    rec, _ = recorded_lap(driven)
    bp = BuildParams(car_half_width=0.15, safety_margin=0.10, v_cap=5.0)
    res = build_repeat_path(rec.lap_xy(1), rec.p0, grid, bp)
    info = res.info
    assert not info['used_reference']
    assert info['curv_opt'] < info['curv_ref']
    d_box = syn.dist_to_boxes(res.path)
    d_wall = syn.HALF_W - syn.dist_to_centerline(res.path[:, 0], res.path[:, 1])
    assert np.min(d_box) >= MARGIN - 0.02, np.min(d_box)
    assert np.min(d_wall) >= MARGIN - 0.02, np.min(d_wall)
    gaps = np.hypot(*np.diff(np.vstack([res.path, res.path[:1]]), axis=0).T)
    assert gaps.max() < 0.15                              # 닫혀 있고 끊김 없음
    assert info['smoothing_sigma'] > 0.0
    assert info['max_curvature'] <= math.tan(bp.max_steer) / bp.wheelbase
    assert info['t_total'] < 2.0, info['t_total']
    assert len(res.speeds) == len(res.path)
    squared_speed_delta = np.roll(res.speeds ** 2, -1) - res.speeds ** 2
    assert np.all(squared_speed_delta <= 2.0 * bp.a_acc * gaps + 1e-6)
    assert np.all(-squared_speed_delta <= 2.0 * bp.a_dec * gaps + 1e-6)


def test_premapped_path_accepts_stationary_start(grid, driven):
    rec, _ = recorded_lap(driven)
    bp = BuildParams(v_cap=5.0)
    result = build_repeat_path(rec.lap_xy(1), rec.p0, grid, bp, start_xy=rec.p0)
    assert not result.info['used_reference']
    tracker = PathTracker(result.path, result.speeds, TrackerParams(speed_step=0.2))
    heading = driven[1][0]
    for t in (0.0, 1.1):
        speed, _, active, reason, _ = tracker.step(t, *rec.p0, heading, 0., 0., 0.)
    assert active, reason
    assert speed == pytest.approx(0.2)


def test_build_rejects_path_beyond_steering_limit(grid, driven):
    rec, _ = recorded_lap(driven)
    with pytest.raises(BuildError, match='조향 한계'):
        build_repeat_path(rec.lap_xy(1), rec.p0, grid, BuildParams(max_steer=0.05))


def test_build_fails_cleanly_on_empty_map(driven):
    rec, _ = recorded_lap(driven)
    grid = GridMap(np.full((50, 50), -1, np.int16), 0.05, -1.0, -1.0)
    with pytest.raises(BuildError):
        build_repeat_path(rec.lap_xy(1), rec.p0, grid, BuildParams())


# ------------------------------------------------------------------ speed
def test_speed_profile_limits():
    ss = np.arange(0, syn.L, 0.1)
    pts = np.array([syn.centerline(s)[:2] for s in ss])
    ds = syn.L / len(ss)
    a_lat, a_acc, a_dec = 3.0, 2.0, 3.0
    v, k = speed_profile(pts, ds, 1.5, a_lat, a_acc, a_dec, 0.8)
    assert np.all(v ** 2 * np.abs(k) <= a_lat + 1e-6)
    prev = np.roll(v, 1)
    assert np.all(v ** 2 - prev ** 2 <= 2 * a_acc * ds + 1e-6)      # 가속 (원형 경계 포함)
    assert np.all(prev ** 2 - v ** 2 <= 2 * a_dec * ds + 1e-6)      # 감속
    assert v.max() <= 1.5 + 1e-9 and v.min() >= 0.8 - 1e-9


def test_speed_profile_tight_curve_slows_down():
    th = np.linspace(0, 2 * np.pi, 200, endpoint=False)
    pts = np.stack([np.cos(th), np.sin(th)], axis=1)     # 반지름 1 m
    v, k = speed_profile(pts, 2 * np.pi / 200, 5.0, 3.0, 2.0, 3.0, 0.5)
    assert np.allclose(np.abs(k), 1.0, atol=0.01)
    assert np.allclose(v, math.sqrt(3.0), atol=0.02)


def test_curvature_sign():
    th = np.linspace(0, 2 * np.pi, 100, endpoint=False)
    ccw = np.stack([2 * np.cos(th), 2 * np.sin(th)], axis=1)
    assert np.all(curvature_closed(ccw) > 0) and np.all(curvature_closed(ccw[::-1]) < 0)


# ------------------------------------------------------------------ MAP 조향
def test_steering_lookup_interpolates_miru_csv_and_saturates(tmp_path):
    csv = tmp_path / 'steering.csv'
    csv.write_text('0,1,3\n0,0,0\n0.1,1,3\n0.1,1,3\n0.2,2,6\n0.3,3,nan\n')
    lookup = SteeringLookup.from_csv(csv)
    assert lookup.angle(3.0, 2.0) == pytest.approx(0.15)
    assert lookup.angle(-3.0, 2.0) == pytest.approx(-0.15)
    assert lookup.angle(8.0, 2.0) == pytest.approx(0.20)
    assert lookup.angle(8.0, 1.0) == pytest.approx(0.30)
    assert lookup.angle(1.0, 0.2) is None
    assert lookup.angle(1.0, 3.1) is None


def test_kinematic_steering_lookup_agrees_with_bicycle_model():
    lookup = SteeringLookup.kinematic(0.33, 0.4, 7.0)
    speed, curvature = 3.24, 0.6
    assert lookup.angle(speed ** 2 * curvature, speed) == pytest.approx(
        math.atan(0.33 * curvature), abs=1e-4)


# ------------------------------------------------------------------ tracker
def straight_tracker(**kw):
    xs = np.arange(-20.0, 20.0, 0.1)                    # 긴 직선 (원형 경로의 일부처럼 사용)
    path = np.stack([xs, np.zeros_like(xs)], axis=1)
    return PathTracker(path, np.full(len(xs), 1.0), TrackerParams(**kw))


def test_tracker_on_path_goes_straight_and_engages_after_1s():
    tr = straight_tracker()
    t, x = 0.0, 0.0
    actives = []
    for _ in range(60):                                  # 40 Hz, 1.5 s
        v, s, act, _, _ = tr.step(t, x, 0.0, 0.0, 1.0, 0.0, 0.0, None)
        assert abs(s) < 1e-6 and abs(v - 1.0) < 1e-9
        actives.append(act)
        t += 0.025
        x += 0.025
    assert not actives[0] and not any(actives[:39]) and actives[-1]   # 1 s 연속 정상 뒤 active


def test_tracker_lateral_error_deactivates_and_steers_back():
    tr = straight_tracker()
    tr.active = True
    _, s, act, reason, changed = tr.step(0.0, 0.0, 0.4, 0.0, 1.0, 0.0, 0.0, None)
    assert not act and changed and '횡오차' in reason
    assert s < 0.0                                       # 왼쪽으로 벗어났으면 오른쪽으로 조향


def test_tracker_requests_lookup_at_measured_speed_and_required_lateral_accel():
    class Lookup:
        def angle(self, lateral_accel, speed):
            assert lateral_accel < 0.0
            assert speed == 2.0
            return -0.18

    tr = straight_tracker(predict_t=0.0)
    tr.steering_lookup = Lookup()
    desired_speed, steer, *_ = tr.step(0.0, 0.0, 0.1, 0.0, 2.0, 0.0, 0.0)
    assert desired_speed == 1.0
    assert steer == -0.18


def test_camera_boundary_blocks_repeat_until_clear_for_one_second():
    tr = straight_tracker()
    tr.active = True
    close_right = ((-1, np.array([[0.3, -0.20], [2.0, -0.20]])),)
    clear_right = ((-1, np.array([[0.3, -0.40], [2.0, -0.40]])),)
    _, _, active, reason, changed = tr.step(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, lane_edges=close_right)
    assert not active and changed and '경계 여유 부족' in reason
    for t, expected in ((0.1, False), (0.9, False), (1.2, True)):
        assert tr.step(t, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, lane_edges=clear_right, lane_required=True)[2] == expected
    _, _, active, reason, _ = tr.step(1.3, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, lane_required=True)
    assert not active and '경계 미확인' in reason


def test_camera_boundary_checks_steering_ahead_of_current_position():
    edges = ((1, np.array([[0.3, 0.50], [2.0, 0.50]])),)
    p = TrackerParams()
    assert not lane_check(edges, True, 1.0, 0.0, 1.5, 0.0, p)
    assert '경계 여유 부족' in lane_check(edges, True, 1.0, 0.0, 1.5, 0.25, p)


def test_tracker_obstacle_on_path_deactivates_then_recovers():
    tr = straight_tracker()
    tr.active = True
    obs = np.array([[1.0, 0.0], [1.02, 0.05], [1.04, -0.05]])         # 1 m 앞 경로 위 3점
    _, _, act, reason, _ = tr.step(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, obs)
    assert not act and '장애물' in reason
    t, x, acts = 0.025, 0.025, []
    for _ in range(45):
        _, _, act, _, _ = tr.step(t, x, 0.0, 0.0, 1.0, 0.0, 0.0, None)
        acts.append(act)
        t += 0.025
        x += 0.025
    assert not any(acts[:39]) and acts[-1]               # 장애물 사라지고 1 s 뒤 복귀


def test_tracker_wall_points_beside_path_do_not_trigger():
    tr = straight_tracker(car_half_width=0.15)
    tr.active = True
    wall = np.stack([np.linspace(0, 3, 60), np.full(60, 0.30)], axis=1)  # 경로 옆 0.30 m 벽 (> 0.20)
    _, _, act, _, _ = tr.step(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, wall)
    assert act


def test_tracker_ignores_known_map_points_but_not_new_or_misplaced():
    """지도에 있는 벽(경로 옆 0.18 m)은 무시, 지도에 없는 물체와 위치가 틀려 벽에서 벗어난 점은 감지."""
    wall_y = 0.18                                          # car_half_width+0.05(0.20)보다 가까운 벽

    def known(pts):                                        # 지도: y = 0.18 직선 벽까지 거리
        return np.abs(np.asarray(pts)[:, 1] - wall_y)
    wall = np.stack([np.linspace(0, 3, 60), np.full(60, wall_y)], axis=1)
    xs = np.arange(-20.0, 20.0, 0.1)
    path = np.stack([xs, np.zeros_like(xs)], axis=1)

    tr = PathTracker(path, np.full(len(xs), 1.0), TrackerParams(), known_clearance=known)
    tr.active = True
    _, _, act, _, _ = tr.step(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, wall)
    assert act                                             # 이미 아는 벽 → 유지

    tr = PathTracker(path, np.full(len(xs), 1.0), TrackerParams(), known_clearance=known)
    tr.active = True
    new_box = np.array([[1.0, -0.05], [1.02, 0.0], [1.04, -0.08]])   # 지도 벽에서 0.18~0.26 m
    _, _, act, reason, _ = tr.step(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, np.vstack([wall, new_box]))
    assert not act and '장애물' in reason

    tr = PathTracker(path, np.full(len(xs), 1.0), TrackerParams(), known_clearance=known)
    tr.active = True
    shifted = wall - np.array([0.0, 0.15])                 # 위치추정이 0.15 m 틀려 벽 점이 경로 위로
    _, _, act, reason, _ = tr.step(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, shifted)
    assert not act and '장애물' in reason


def test_tracker_tf_age_heading_and_jump():
    for kwargs, reason_key in ((dict(tf_age=0.5), 'TF'), (dict(yaw=math.radians(50)), '방향')):
        tr = straight_tracker()
        tr.active = True
        yaw = kwargs.get('yaw', 0.0)
        _, _, act, reason, _ = tr.step(0.0, 0.0, 0.0, yaw, 1.0, 0.0, kwargs.get('tf_age', 0.0), None)
        assert not act and reason_key in reason
    tr = straight_tracker()
    tr.step(0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, None)
    tr.active = True
    _, _, act, reason, _ = tr.step(0.025, 0.5, 0.0, 0.0, 1.0, 0.0, 0.0, None)
    assert not act and '점프' in reason


def test_tracker_speed_uses_minimum_ahead():
    xs = np.arange(0.0, 10.0, 0.1)
    v = np.full(len(xs), 2.0)
    v[3:6] = 0.9                                          # 0.3~0.5 m 앞이 느림
    tr = PathTracker(np.stack([xs, np.zeros_like(xs)], axis=1), v, TrackerParams(predict_t=0.0))
    spd, _, _, _, _ = tr.step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, None)
    assert spd == pytest.approx(0.9)


# ------------------------------------------------------------------ fsm
def test_fsm_repeat_flow():
    f = LapFSM(enable_repeat=True)
    assert f.should_start(0.5)
    f.started()
    assert f.state == RECORD
    f.lap_completed(1)
    assert f.state == BUILD
    f.build_finished(True)
    assert f.state == REPEAT
    for lap in (2, 3, 4):
        assert not f.lap_completed(lap)
        assert f.state == REPEAT


def test_fsm_record_only_and_failed():
    f = LapFSM(enable_repeat=False)
    f.started()
    f.lap_completed(1)
    f.build_finished(True)
    assert f.state == RECORD_ONLY
    assert not f.lap_completed(3)
    assert f.state == RECORD_ONLY
    g = LapFSM(enable_repeat=True)
    g.started()
    g.lap_completed(1)
    g.build_finished(False)
    assert g.state == FAILED
    assert not g.lap_completed(3)
    assert g.state == FAILED


def test_saved_course_tracker_starts_from_standstill():
    """실측 속도 + speed_step만으로는 멈춘 실차가 출발하지 못한다(0.2 m/s 명령 → 정지 마찰로 실측 0 유지).
    start_speed가 있으면 정지 상태에서도 그 속도 이상을 요청하고, 경로 목표 속도는 넘지 않는다."""
    path = np.stack([np.linspace(0.0, 10.0, 101), np.zeros(101)], axis=1)
    tp = TrackerParams(speed_step=0.2)
    v0, *_ = PathTracker(path, np.full(101, 1.5), tp).step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert v0 == pytest.approx(0.2)                      # 예전 동작: 정지 상태에서 0.2 m/s에 머묾
    tp = TrackerParams(speed_step=0.2, start_speed=0.8)
    v1, *_ = PathTracker(path, np.full(101, 1.5), tp).step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert v1 == pytest.approx(0.8)
    v2, *_ = PathTracker(path, np.full(101, 0.5), tp).step(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert v2 == pytest.approx(0.5)                      # 목표 속도가 더 낮으면 목표 속도
