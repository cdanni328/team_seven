"""fusion.py 단위 테스트 (구현명세서 6.3)."""
import math

import numpy as np

from lane_scan_fusion.fusion import LaneMemory, fuse_scan, is_full_circle, quat_to_rot, transform_xy

N = 1515
AMIN = -math.pi
AINC = 2.0 * math.pi / (N - 1)          # YDLIDAR TEA처럼 -π~π, 1515점


def beam(angle):
    return int(round((angle - AMIN) / AINC)) % N


def left_line(y=0.4, x0=-2.0, x1=2.0, step=0.05):
    xs = np.arange(x0, x1 + 1e-9, step)
    return np.stack([xs, np.full_like(xs, y)], axis=1)


def test_left_lane_line_shortens_left_beams_only():
    ranges = np.full(N, 5.0, np.float32)
    fused, rep = fuse_scan(ranges, AMIN, AINC, 0.05, 12.0, left_line(0.4))
    assert abs(fused[beam(math.pi / 2)] - 0.4) < 0.02
    assert abs(fused[beam(math.pi / 4)] - 0.4 * math.sqrt(2)) < 0.05
    assert fused[beam(-math.pi / 2)] == 5.0
    assert fused[beam(0.0)] == 5.0                   # 정면은 차선과 평행 → 그대로
    assert rep[beam(math.pi / 2)] and not rep[beam(-math.pi / 2)]


def test_line_has_no_gaps_on_side():
    """옆쪽 빔(30°~150°)이 빠짐없이 차선 거리로 바뀌어야 지도에서 차선이 끊기지 않음."""
    ranges = np.full(N, 5.0, np.float32)
    fused, _ = fuse_scan(ranges, AMIN, AINC, 0.05, 12.0, left_line(0.4, -3.0, 3.0))
    for a in np.linspace(math.radians(30), math.radians(150), 200):
        expect = 0.4 / math.sin(a)
        assert abs(fused[beam(a)] - expect) < 0.03 + 0.02 * expect


def test_lane_farther_than_lidar_keeps_lidar():
    ranges = np.full(N, 0.2, np.float32)              # 가까운 장애물
    fused, rep = fuse_scan(ranges, AMIN, AINC, 0.05, 12.0, left_line(0.4))
    assert np.all(fused == 0.2) and not rep.any()


def test_invalid_lidar_values_are_replaced_by_lane():
    ranges = np.full(N, np.inf, np.float32)
    ranges[::3] = 0.0
    ranges[1::3] = np.nan
    fused, rep = fuse_scan(ranges, AMIN, AINC, 0.05, 12.0, left_line(0.4))
    i = beam(math.pi / 2)
    assert abs(fused[i] - 0.4) < 0.02 and rep[i]
    j = beam(-math.pi / 2)                            # 가상 점이 없는 빔은 원래 값(inf/0/NaN) 그대로
    assert not rep[j]
    assert (np.isnan(fused[j]) and np.isnan(ranges[j])) or fused[j] == ranges[j]


def test_angle_wrap_behind():
    """뒤쪽(±π) 점은 배열 양 끝 빔 모두를 채워야 함."""
    ranges = np.full(N, 5.0, np.float32)
    pts = np.array([[-1.0, 0.0]])
    fused, rep = fuse_scan(ranges, AMIN, AINC, 0.05, 12.0, pts)
    assert rep[0] and rep[N - 1]
    assert abs(fused[0] - 1.0) < 1e-6 and abs(fused[N - 1] - 1.0) < 1e-6
    assert rep[1] and rep[N - 2]                      # 각도 폭만큼 이웃까지


def test_partial_fov_scan_ignores_points_outside():
    n = 271
    amin, ainc = -math.radians(135), math.radians(1.0)
    assert not is_full_circle(n, ainc)
    ranges = np.full(n, 5.0, np.float32)
    fused, rep = fuse_scan(ranges, amin, ainc, 0.05, 12.0, np.array([[-1.0, 0.0], [1.0, 0.0]]))
    assert rep.sum() > 0
    assert abs(fused[135] - 1.0) < 1e-6               # 정면
    assert fused[0] == 5.0 and fused[-1] == 5.0       # 뒤쪽 점은 시야 밖


def test_points_outside_range_limits_ignored():
    ranges = np.full(N, 5.0, np.float32)
    fused, rep = fuse_scan(ranges, AMIN, AINC, 0.5, 12.0, np.array([[0.1, 0.0], [20.0, 0.0]]))
    assert not rep.any() and np.all(fused == 5.0)


def test_empty_memory_returns_input():
    ranges = np.random.default_rng(0).uniform(0.1, 8.0, N).astype(np.float32)
    fused, rep = fuse_scan(ranges, AMIN, AINC, 0.05, 12.0, np.zeros((0, 2)))
    assert np.array_equal(fused, ranges) and not rep.any()


def test_memory_dedup_prune_radius_and_age():
    m = LaneMemory(grid=0.05, radius=4.0, max_age=5.0)
    m.add(np.array([[1.001, 0.001], [1.002, 0.002]]), t=0.0)      # 같은 칸 → 1개
    assert len(m) == 1
    m.add(np.array([[10.0, 0.0]]), t=0.0)
    m.add(np.array([[2.0, 0.0]]), t=4.0)
    m.prune((0.0, 0.0), now=4.5)
    pts = m.points()
    assert len(pts) == 2 and not np.any(pts[:, 0] > 5)             # 반경 밖(10 m) 삭제
    m.prune((0.0, 0.0), now=6.0)                                    # 0초에 본 점은 5초 지나 삭제
    assert len(m) == 1 and m.points()[0, 0] == 2.0


def test_memory_keeps_latest_time_per_cell():
    m = LaneMemory(grid=0.05, radius=4.0, max_age=5.0)
    m.add(np.array([[1.0, 0.0]]), t=0.0)
    m.add(np.array([[1.01, 0.01]]), t=4.0)                          # 같은 칸을 다시 봄 → 시각 갱신
    m.prune((0.0, 0.0), now=6.0)
    assert len(m) == 1


def test_transform_yaw_and_flipped_lidar():
    yaw = math.pi / 2
    R = quat_to_rot(0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))
    out = transform_xy(np.array([[1.0, 0.0]]), R, np.array([0.5, 0.0, 0.1]))
    assert np.allclose(out, [[0.5, 1.0]], atol=1e-9)
    R_flip = quat_to_rot(1.0, 0.0, 0.0, 0.0)                         # roll π (뒤집어 단 LiDAR)
    out = transform_xy(np.array([[1.0, 0.4]]), R_flip, np.zeros(3))
    assert np.allclose(out, [[1.0, -0.4]], atol=1e-9)
