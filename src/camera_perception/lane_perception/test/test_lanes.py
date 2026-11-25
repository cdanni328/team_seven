"""lanes.py 단위 테스트 (구현명세서 6.1)."""
import cv2
import numpy as np
import pytest

from lane_perception.lanes import (LaneDetector, LaneFit, LaneParams, centerline, filter_blobs,
                                   fit_lane, split_left_right, validate)
from lane_perception.masks import HsvMask, make_backend


def tape_points(rng, y_of_x, x0=0.3, x1=2.5, n=600, tape_w=0.05, noise=0.01):
    """테이프 한 줄을 흉내 낸 바닥 점 (폭 tape_w 띠 + 가우시안 잡음)."""
    x = rng.uniform(x0, x1, n)
    y = y_of_x(x) + rng.uniform(-tape_w / 2, tape_w / 2, n) + rng.normal(0.0, noise, n)
    return np.stack([x, y], axis=1)


def with_outliers(rng, pts, ratio=0.2):
    k = int(len(pts) * ratio / (1.0 - ratio))
    out = np.stack([rng.uniform(0.3, 2.5, k), rng.uniform(-1.0, 1.0, k)], axis=1)
    return np.vstack([pts, out])


def test_fit_lane_recovers_straight_lane_with_outliers():
    rng = np.random.default_rng(1)
    p = LaneParams()
    for y0 in (0.4, -0.4):
        pts = with_outliers(rng, tape_points(rng, lambda x, y0=y0: np.full_like(x, y0)))
        fit = fit_lane(pts, p, np.random.default_rng(0))
        assert fit is not None
        assert abs(fit.y(1.0) - y0) < 0.02


def test_fit_lane_recovers_curve():
    rng = np.random.default_rng(2)
    p = LaneParams()
    coeffs = np.array([0.15, 0.05, 0.4])
    pts = with_outliers(rng, tape_points(rng, lambda x: np.polyval(coeffs, x)))
    fit = fit_lane(pts, p, np.random.default_rng(0))
    assert fit is not None
    for x in (0.5, 1.0, 2.0):
        assert abs(fit.y(x) - np.polyval(coeffs, x)) < 0.02


def test_fit_lane_rejects_too_few_points():
    p = LaneParams()
    pts = np.stack([np.linspace(0.3, 1.0, 10), np.zeros(10)], axis=1)
    assert fit_lane(pts, p, np.random.default_rng(0)) is None


def test_single_lane_centerline_offset_half_width():
    p = LaneParams(lane_width=0.8)
    left = LaneFit(np.array([0.0, 0.0, 0.4]), 1.0, 0.3, 2.0, 100)
    c = centerline(left, None, p)
    assert len(c) > 0
    assert np.allclose(c[:, 1], 0.0, atol=1e-9)        # 왼쪽 차선 y=0.4 → 중심 y=0.0
    right = LaneFit(np.array([0.0, 0.0, -0.4]), 1.0, 0.3, 2.0, 100)
    c = centerline(None, right, p)
    assert np.allclose(c[:, 1], 0.0, atol=1e-9)


def test_single_lane_offset_follows_normal_on_curve():
    p = LaneParams(lane_width=0.8)
    left = LaneFit(np.array([0.2, 0.0, 0.4]), 1.0, 0.3, 2.0, 100)
    c = centerline(left, None, p)
    for x, y in c:
        # 곡선까지 최단거리가 lane_width/2 인지 (촘촘한 곡선 점으로 근사)
        xs = np.linspace(0.0, 3.0, 30001)
        d = np.min(np.hypot(xs - x, left.y(xs) - y))
        assert abs(d - 0.4) < 2e-3


def test_both_lanes_centerline_is_average_and_ordered():
    p = LaneParams(lane_width=0.8)
    left = LaneFit(np.array([0.0, 0.1, 0.4]), 1.0, 0.3, 2.2, 100)
    right = LaneFit(np.array([0.0, 0.1, -0.4]), 1.0, 0.3, 1.8, 100)
    c = centerline(left, right, p)
    assert np.all(np.diff(c[:, 0]) > 0)                # 가까운 순, x 증가
    assert c[0, 0] == pytest.approx(0.3)
    assert c[-1, 0] <= 1.8 + 1e-9                      # 짧은 쪽 차선까지만
    assert np.allclose(c[:, 1], 0.1 * c[:, 0], atol=1e-9)


def test_validate_drops_worse_side_when_width_wrong():
    p = LaneParams(lane_width=0.8)
    left = LaneFit(np.array([0.0, 0.0, 0.4]), 0.9, 0.3, 2.0, 100)
    right = LaneFit(np.array([0.0, 0.0, -1.0]), 0.6, 0.3, 2.0, 100)   # 간격 1.4 m
    prev = {'left': None, 'right': None}
    lf, rf = validate(left, right, prev, 0.0, p)
    assert lf is left and rf is None


def test_validate_keeps_both_when_width_ok():
    p = LaneParams(lane_width=0.8)
    left = LaneFit(np.array([0.0, 0.0, 0.42]), 0.9, 0.3, 2.0, 100)
    right = LaneFit(np.array([0.0, 0.0, -0.38]), 0.6, 0.3, 2.0, 100)
    lf, rf = validate(left, right, {'left': None, 'right': None}, 0.0, p)
    assert lf is left and rf is right


def test_validate_drops_jump_only_within_memory_time():
    p = LaneParams(lane_width=0.8)
    prev = {'left': (0.4, 0.0), 'right': None}
    jumped = LaneFit(np.array([0.0, 0.0, 0.9]), 0.9, 0.3, 2.0, 100)
    lf, _ = validate(jumped, None, prev, 0.1, p)
    assert lf is None
    assert prev['left'] == (0.4, 0.0)                  # 버린 쪽은 기억을 갱신하지 않음
    lf, _ = validate(jumped, None, prev, 0.5, p)       # 0.3 s 지나면 받아들임
    assert lf is jumped


def test_blob_filter_removes_box_keeps_strip():
    rng = np.random.default_rng(3)
    p = LaneParams()
    box = np.stack([rng.uniform(1.0, 1.4, 800), rng.uniform(-0.2, 0.2, 800)], axis=1)
    strip = np.stack([rng.uniform(0.5, 2.0, 800), rng.uniform(0.575, 0.625, 800)], axis=1)
    blobs = filter_blobs(np.vstack([box, strip]), p)
    assert len(blobs) == 1
    assert np.all(np.abs(blobs[0][:, 1] - 0.6) < 0.05)


def test_blob_filter_joins_sparse_far_points():
    """먼 곳은 픽셀 간격이 넓어 점이 띄엄띄엄 → 팽창으로 이어져 한 덩어리가 되어야 함."""
    p = LaneParams()
    near = np.stack([np.linspace(0.3, 1.5, 300), np.full(300, 0.4)], axis=1)
    far = np.stack([np.arange(1.6, 3.0, 0.15), np.full(len(np.arange(1.6, 3.0, 0.15)), 0.4)], axis=1)
    blobs = filter_blobs(np.vstack([near, far]), p)
    assert len(blobs) == 1
    assert blobs[0][:, 0].max() > 2.8


def test_split_without_prev_uses_near_y_sign():
    rng = np.random.default_rng(4)
    p = LaneParams()
    # 왼쪽으로 크게 휘는 커브: 오른쪽 차선도 멀리서는 y > 0 이 됨
    left = tape_points(rng, lambda x: 0.4 + 0.3 * x ** 2)
    right = tape_points(rng, lambda x: -0.4 + 0.3 * x ** 2)
    lp, rp = split_left_right(filter_blobs(np.vstack([left, right]), p), None, p)
    assert len(lp) > 300 and len(rp) > 300             # 왼쪽 차선은 x≈1.9 m부터 y_max(1.5 m) 밖이라 잘림
    # 각 점이 자기 곡선 위에 있어야 함 (반대쪽 곡선과는 0.8 m 떨어져 있음)
    assert np.all(np.abs(lp[:, 1] - (0.4 + 0.3 * lp[:, 0] ** 2)) < 0.1)
    assert np.all(np.abs(rp[:, 1] - (-0.4 + 0.3 * rp[:, 0] ** 2)) < 0.1)
    assert np.mean(rp[:, 1] > 0) > 0.2                 # 오른쪽 차선 점의 일부는 실제로 y > 0


def test_detector_end_to_end_two_lanes():
    rng = np.random.default_rng(5)
    det = LaneDetector(LaneParams(lane_width=0.8))
    pts = np.vstack([tape_points(rng, lambda x: 0.4 + 0.05 * x),
                     tape_points(rng, lambda x: -0.4 + 0.05 * x)])
    res = det.process(pts, 0.0)
    assert res.left is not None and res.right is not None
    assert len(res.center) > 15 and res.center[-1, 0] > 2.0     # lane_follower가 2 m까지 쓸 수 있게
    assert np.allclose(res.center[:, 1], 0.05 * res.center[:, 0], atol=0.03)
    assert len(res.left_pts) > 0 and len(res.right_pts) > 0
    # 다음 프레임은 직전 중심선으로 좌우를 나눔
    res2 = det.process(pts, 0.033)
    assert res2.left is not None and res2.right is not None


def test_detector_no_points_gives_empty():
    det = LaneDetector()
    res = det.process(np.zeros((0, 2)), 0.0)
    assert res.center.shape == (0, 2) and res.left is None and res.right is None


def test_hsv_mask_keeps_yellow_rejects_orange():
    img = np.full((120, 160, 3), (110, 110, 110), np.uint8)        # 회색 바닥 (BGR)
    img[:, 20:30] = (0, 210, 230)                                    # 노란 테이프 (H 약 27)
    img[40:80, 90:130] = (20, 120, 240)                              # 주황 박스 (H 약 11)
    m = HsvMask()(img)
    assert m[:, 22:28].mean() > 250
    assert m[45:75, 95:125].max() == 0
    assert m[:, 50:80].max() == 0


def test_make_backend():
    assert isinstance(make_backend('hsv'), HsvMask)
    with pytest.raises(NotImplementedError):
        make_backend('yolo')
    with pytest.raises(ValueError):
        make_backend('nope')


def test_hsv_values_used():
    img = np.zeros((10, 10, 3), np.uint8)
    img[:] = cv2.cvtColor(np.uint8([[[27, 200, 200]]]), cv2.COLOR_HSV2BGR)[0, 0]
    assert HsvMask(h_min=18, h_max=35)(img).min() == 255
    assert HsvMask(h_min=30, h_max=35)(img).max() == 0
