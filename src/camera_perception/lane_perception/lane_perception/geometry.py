"""BEV(바닥 평면) 변환 (ROS 의존성 없음).

H_img_to_ground: 처리 해상도 기준 픽셀 (u, v) → base_link 바닥 좌표 (x 앞, y 왼쪽) [m].
동차좌표 w의 부호를 '카메라 앞 바닥이면 양수'가 되도록 맞춰 두고, w <= 0인 점(지평선 위)은 버린다.
"""
import math

import numpy as np
import yaml


class Homography:
    def __init__(self, H, width, height, calibrated=True):
        self.H = np.asarray(H, dtype=float).reshape(3, 3)
        self.H_inv = np.linalg.inv(self.H)
        self.width = int(width)
        self.height = int(height)
        self.calibrated = bool(calibrated)


def apply_h(H, pts):
    """pts (N,2) → (변환된 점 (N,2), 유효 여부 (N,)). w <= 0 이면 유효하지 않음."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    if len(pts) == 0:
        return np.zeros((0, 2)), np.zeros(0, dtype=bool)
    hom = np.hstack([pts, np.ones((len(pts), 1))]) @ np.asarray(H, dtype=float).T
    w = hom[:, 2]
    valid = w > 1e-9
    out = np.full((len(pts), 2), np.nan)
    out[valid] = hom[valid, :2] / w[valid, None]
    return out, valid


def pixels_to_ground(hom, uv):
    return apply_h(hom.H, uv)


def ground_to_pixels(hom, xy):
    return apply_h(hom.H_inv, xy)


def normalize_sign(H, ref_pixels):
    """기준 픽셀(바닥이 보이는 점)들에서 w가 양수가 되도록 H의 부호를 맞춘다."""
    H = np.asarray(H, dtype=float)
    ref = np.asarray(ref_pixels, dtype=float).reshape(-1, 2)
    w = (np.hstack([ref, np.ones((len(ref), 1))]) @ H.T)[:, 2]
    return -H if np.mean(w) < 0 else H


def compute_homography(image_points, ground_points):
    """4개 이상 대응점 → H_img_to_ground. 4개면 정확히 맞추고, 더 많으면 최소제곱(DLT)."""
    import cv2
    img = np.asarray(image_points, dtype=np.float64).reshape(-1, 2)
    gnd = np.asarray(ground_points, dtype=np.float64).reshape(-1, 2)
    if len(img) != len(gnd) or len(img) < 4:
        raise ValueError('대응점은 4개 이상, 같은 개수여야 합니다')
    if len(img) == 4:
        H = cv2.getPerspectiveTransform(img.astype(np.float32), gnd.astype(np.float32))
    else:
        H, _ = cv2.findHomography(img, gnd, 0)
    if H is None:
        raise ValueError('homography 계산 실패 (점들이 한 직선 위에 있는지 확인)')
    H = H / H[2, 2] if abs(H[2, 2]) > 1e-12 else H
    return normalize_sign(H, img)


def example_homography(width, height, cam_x, cam_z, pitch, hfov_deg):
    """핀홀 카메라 가정으로 만든 예시 homography (캘리브레이션 전 기본값 생성용).

    카메라는 base_link 기준 (cam_x, 0, cam_z), 아래로 pitch [rad] 숙임, 수평 화각 hfov_deg.
    """
    fx = (width / 2.0) / math.tan(math.radians(hfov_deg) / 2.0)
    cx, cy = width / 2.0, height / 2.0
    c, s = math.cos(pitch), math.sin(pitch)
    fwd = np.array([c, 0.0, -s])
    up = np.array([s, 0.0, c])
    left = np.array([0.0, 1.0, 0.0])

    def project(x, y):
        d = np.array([x - cam_x, y, -cam_z])
        zo = fwd @ d
        return fx * (-(left @ d)) / zo + cx, fx * (-(up @ d)) / zo + cy

    ground = [(0.6, 0.3), (0.6, -0.3), (1.6, 0.5), (1.6, -0.5)]
    pixels = [project(x, y) for x, y in ground]
    return compute_homography(pixels, ground), pixels, ground


def load_homography(path):
    with open(path, 'r', encoding='utf-8') as f:
        d = yaml.safe_load(f)
    H = np.asarray(d['H_img_to_ground'], dtype=float).reshape(3, 3)
    return Homography(H, d['process_width'], d['process_height'], d.get('calibrated', True))


def save_homography(path, H, width, height, image_points=None, ground_points=None,
                    calibrated=True, note=''):
    d = {
        'process_width': int(width),
        'process_height': int(height),
        'calibrated': bool(calibrated),
        'H_img_to_ground': [float(v) for v in np.asarray(H, dtype=float).reshape(-1)],
    }
    if image_points is not None:
        d['image_points'] = [[float(u), float(v)] for u, v in np.asarray(image_points).reshape(-1, 2)]
    if ground_points is not None:
        d['ground_points'] = [[float(x), float(y)] for x, y in np.asarray(ground_points).reshape(-1, 2)]
    with open(path, 'w', encoding='utf-8') as f:
        if note:
            for line in note.strip().splitlines():
                f.write(f'# {line}\n')
        yaml.safe_dump(d, f, allow_unicode=True, sort_keys=False)
