"""geometry.py 단위 테스트 (구현명세서 6.1)."""
import numpy as np

from lane_perception.geometry import (Homography, compute_homography, example_homography, ground_to_pixels,
                                      load_homography, pixels_to_ground, save_homography)


def make_hom():
    H, _, _ = example_homography(640, 360, cam_x=0.25, cam_z=0.20, pitch=0.35, hfov_deg=70.0)
    return Homography(H, 640, 360)


def test_round_trip_ground_pixel_ground_under_1mm():
    hom = make_hom()
    xs, ys = np.meshgrid(np.linspace(0.4, 3.0, 14), np.linspace(-1.0, 1.0, 11))
    g = np.stack([xs.ravel(), ys.ravel()], axis=1)
    uv, ok1 = ground_to_pixels(hom, g)
    g2, ok2 = pixels_to_ground(hom, uv)
    assert ok1.all() and ok2.all()
    assert np.max(np.hypot(*(g2 - g).T)) < 1e-3


def test_points_above_horizon_are_invalid():
    hom = make_hom()
    _, ok = pixels_to_ground(hom, np.array([[320.0, 0.0], [320.0, 359.0]]))
    assert not ok[0] and ok[1]                 # 화면 맨 위(하늘) 무효, 맨 아래(바닥) 유효


def test_near_ground_is_lower_in_image():
    hom = make_hom()
    uv, _ = ground_to_pixels(hom, np.array([[0.5, 0.0], [2.0, 0.0], [1.0, 0.5]]))
    assert uv[0, 1] > uv[1, 1]                 # 가까운 점이 화면 아래
    assert abs(uv[0, 0] - 320.0) < 1.0         # 정면은 화면 가운데
    assert uv[2, 0] < 320.0                    # 왼쪽(y>0) 점은 화면 왼쪽


def test_compute_homography_exact_on_4_points():
    img = np.array([[100.0, 300.0], [540.0, 300.0], [400.0, 200.0], [240.0, 200.0]])
    gnd = np.array([[0.6, 0.3], [0.6, -0.3], [1.5, -0.4], [1.5, 0.4]])
    hom = Homography(compute_homography(img, gnd), 640, 360)
    g, ok = pixels_to_ground(hom, img)
    assert ok.all() and np.allclose(g, gnd, atol=1e-6)


def test_save_load(tmp_path):
    hom = make_hom()
    path = tmp_path / 'h.yaml'
    save_homography(path, hom.H, 640, 360, calibrated=False, note='테스트')
    h2 = load_homography(path)
    assert h2.width == 640 and h2.height == 360 and not h2.calibrated
    assert np.allclose(h2.H, hom.H)
