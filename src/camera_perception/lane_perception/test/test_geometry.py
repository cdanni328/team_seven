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


# ---- 왜곡 보정 (Undistorter, rectified homography) ----
import cv2  # noqa: E402

from lane_perception.geometry import Undistorter, load_camera_info_yaml, undistorter_from_info  # noqa: E402

# 실제 차량 카메라(FLIR BFS-U3-23S3C, 1280x720 crop) 캘리브레이션 값
K_CAM = np.array([[1049.45, 0.0, 667.52], [0.0, 1050.16, 347.54], [0.0, 0.0, 1.0]])
D_CAM = np.array([-0.345092, 0.144408, 0.000376, -0.000318, -0.030455])
P_CAM = np.array([800.58, 0.0, 639.5, 0.0, 0.0, 800.58, 359.5, 0.0, 0.0, 0.0, 1.0, 0.0])


def make_und():
    return Undistorter(K_CAM, D_CAM, P_CAM, 1280, 720, 640)


def project_ground(xy, cam_x=0.25, cam_z=0.20, pitch=0.35):
    """base_link 바닥 점 → 왜곡이 있는 원본 영상의 처리 해상도(640) 픽셀."""
    c, s = np.cos(pitch), np.sin(pitch)
    R_bc = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])   # base → optical
    R = np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]) @ R_bc
    P = np.c_[xy, np.zeros(len(xy))] - np.array([cam_x, 0.0, cam_z])
    pc = (R @ P.T).T
    uv, _ = cv2.projectPoints(pc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), K_CAM, D_CAM)
    return uv.reshape(-1, 2) * 0.5


def test_undistorter_round_trip_and_lut():
    und = make_und()
    assert (und.width, und.height) == (640, 360)
    uv = np.array([[10.0, 200.0], [320.0, 180.0], [630.0, 350.0], [100.5, 300.25]])
    back = und.rect_to_raw(und.raw_to_rect(uv))
    assert np.max(np.abs(back - uv)) < 0.01
    ints = np.array([[5, 7], [639, 359], [320, 200]])
    assert np.allclose(und.lut[ints[:, 1], ints[:, 0]], und._undistort(ints.astype(float)), atol=1e-6)
    img = np.full((360, 640, 3), 255, np.uint8)
    assert und.rectify_image(img).shape == img.shape


def test_rectified_homography_removes_lens_distortion_error():
    """4점 homography: 원본 픽셀에서 만들면 렌즈 왜곡 때문에 보정점 밖이 틀어지고, 보정 픽셀에서 만들면 맞는다."""
    tape = np.array([[0.6, 0.3], [0.6, -0.3], [0.85, 0.4], [0.85, -0.4]])   # 이 장착값에서 보이는 범위
    xs, ys = np.meshgrid(np.linspace(0.55, 0.85, 7), np.linspace(-0.4, 0.4, 9))
    G = np.stack([xs.ravel(), ys.ravel()], axis=1)
    uv = project_ground(G)
    vis = (uv[:, 0] >= 0) & (uv[:, 0] < 640) & (uv[:, 1] >= 0) & (uv[:, 1] < 360)
    G, uv = G[vis], uv[vis]
    assert len(G) > 30
    und = make_und()
    tp = project_ground(tape)

    raw = Homography(compute_homography(tp, tape), 640, 360)
    g_raw, _ = pixels_to_ground(raw, uv)
    rect = Homography(compute_homography(und.raw_to_rect(tp), tape), 640, 360, rectified=True)
    g_rect, _ = pixels_to_ground(rect, und.raw_to_rect(uv))
    err_raw = np.max(np.hypot(*(g_raw - G).T))
    err_rect = np.max(np.hypot(*(g_rect - G).T))
    assert err_rect < 0.002              # 보정하면 2 mm 이내
    assert err_raw > 5 * err_rect        # 보정하지 않으면 훨씬 큼


def test_rectified_flag_save_load_and_camera_info_yaml(tmp_path):
    hom = make_hom()
    path = tmp_path / 'h.yaml'
    save_homography(path, hom.H, 640, 360, rectified=True)
    assert load_homography(path).rectified
    save_homography(path, hom.H, 640, 360)
    assert not load_homography(path).rectified
    ci = tmp_path / 'ci.yaml'
    ci.write_text(
        'image_width: 1280\nimage_height: 720\ncamera_name: camera\n'
        f'camera_matrix:\n  rows: 3\n  cols: 3\n  data: {K_CAM.ravel().tolist()}\n'
        'distortion_model: plumb_bob\n'
        f'distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: {D_CAM.tolist()}\n'
        f'projection_matrix:\n  rows: 3\n  cols: 4\n  data: {P_CAM.tolist()}\n')
    und = undistorter_from_info(load_camera_info_yaml(ci), 640)
    assert np.allclose(und.K, make_und().K) and und.source_size == (1280, 720)
