"""BEV(바닥 평면) 변환 (ROS 의존성 없음).

H_img_to_ground: 처리 해상도 기준 픽셀 (u, v) → base_link 바닥 좌표 (x 앞, y 왼쪽) [m].
동차좌표 w의 부호를 '카메라 앞 바닥이면 양수'가 되도록 맞춰 두고, w <= 0인 점(지평선 위)은 버린다.

rectified: true인 homography는 '왜곡 보정된(rectified) 처리 해상도 픽셀' 기준이다.
렌즈 왜곡이 큰 카메라는 원본 픽셀에서 바닥 평면이 homography(직선 보존)로 표현되지 않아
4점에서만 맞고 그 사이·바깥은 수 cm~수십 cm 틀어진다. Undistorter로 camera_info(K, D, P)를 써서
원본 픽셀 → 보정 픽셀로 바꾼 뒤 homography를 적용한다.
"""
import math

import numpy as np
import yaml


class Homography:
    def __init__(self, H, width, height, calibrated=True, rectified=False):
        self.H = np.asarray(H, dtype=float).reshape(3, 3)
        self.H_inv = np.linalg.inv(self.H)
        self.width = int(width)
        self.height = int(height)
        self.calibrated = bool(calibrated)
        self.rectified = bool(rectified)     # True면 H는 왜곡 보정된 픽셀 기준


class Undistorter:
    """camera_info의 K, D, P를 처리 해상도(process_width, 비율 유지)로 줄여 원본 ↔ 보정 픽셀을 바꾼다.

    보정 픽셀 = P(앞 3x3) 핀홀 카메라의 픽셀. P가 비어 있으면(0) K를 쓴다.
    원본 → 보정은 처리 해상도 전체 격자에 대해 한 번 계산한 표(lut)로 찾으므로 매 프레임 비용이 거의 없다.
    """

    def __init__(self, K, D, P, width, height, process_width, model='plumb_bob'):
        if model not in ('plumb_bob', 'rational_polynomial', ''):
            raise ValueError(f'지원하지 않는 왜곡 모델: {model} (plumb_bob, rational_polynomial만)')
        s = process_width / float(width)
        self.width = int(process_width)
        self.height = int(round(height * s))
        self.source_size = (int(width), int(height))
        S = np.diag([s, s, 1.0])
        K = np.asarray(K, dtype=float).reshape(3, 3)
        P = np.asarray(P, dtype=float).reshape(-1)
        P3 = P.reshape(3, 4)[:, :3] if P.size == 12 and abs(P[0]) > 1e-9 else K
        self.K = S @ K
        self.P = S @ P3
        self.P_inv = np.linalg.inv(self.P)
        self.D = np.asarray(D, dtype=float).reshape(-1)
        cols, rows = np.meshgrid(np.arange(self.width, dtype=float), np.arange(self.height, dtype=float))
        grid = np.stack([cols.ravel(), rows.ravel()], axis=1)
        self.lut = self._undistort(grid).reshape(self.height, self.width, 2)
        self._maps = None

    def _undistort(self, uv):
        import cv2
        pts = np.asarray(uv, dtype=np.float64).reshape(-1, 1, 2)
        if len(pts) == 0:
            return np.zeros((0, 2))
        crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-9)   # 강한 배럴 왜곡도 수렴하도록
        return cv2.undistortPointsIter(pts, self.K, self.D, None, self.P, crit).reshape(-1, 2)

    def raw_to_rect(self, uv):
        """원본 처리 해상도 픽셀 (N,2) → 보정 픽셀 (N,2). 정수 격자 안이면 표에서, 아니면 직접 계산."""
        uv = np.asarray(uv, dtype=float).reshape(-1, 2)
        ui, vi = np.rint(uv[:, 0]).astype(int), np.rint(uv[:, 1]).astype(int)
        exact = (np.abs(uv[:, 0] - ui) < 1e-9) & (np.abs(uv[:, 1] - vi) < 1e-9)
        inside = exact & (ui >= 0) & (ui < self.width) & (vi >= 0) & (vi < self.height)
        out = np.empty_like(uv)
        out[inside] = self.lut[vi[inside], ui[inside]]
        if (~inside).any():
            out[~inside] = self._undistort(uv[~inside])
        return out

    def rect_to_raw(self, uv):
        """보정 픽셀 (N,2) → 원본 처리 해상도 픽셀 (N,2)."""
        import cv2
        uv = np.asarray(uv, dtype=float).reshape(-1, 2)
        if len(uv) == 0:
            return np.zeros((0, 2))
        n = np.hstack([uv, np.ones((len(uv), 1))]) @ self.P_inv.T
        pts3 = np.hstack([n[:, :2] / n[:, 2:3], np.ones((len(uv), 1))])
        out, _ = cv2.projectPoints(pts3.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.K, self.D)
        return out.reshape(-1, 2)

    def rectify_image(self, img):
        """처리 해상도 원본 영상 → 보정 영상 (같은 크기, 바깥은 검정)."""
        import cv2
        if self._maps is None:
            self._maps = cv2.initUndistortRectifyMap(self.K, self.D, None, self.P,
                                                     (self.width, self.height), cv2.CV_16SC2)
        return cv2.remap(img, self._maps[0], self._maps[1], cv2.INTER_LINEAR)


def load_camera_info_yaml(path):
    """camera_calibration(ost.yaml) 형식 → dict(K, D, P, width, height, model)."""
    with open(path, 'r', encoding='utf-8') as f:
        d = yaml.safe_load(f)
    return {
        'K': np.asarray(d['camera_matrix']['data'], dtype=float).reshape(3, 3),
        'D': np.asarray(d['distortion_coefficients']['data'], dtype=float),
        'P': np.asarray(d.get('projection_matrix', {}).get('data', [0.0] * 12), dtype=float),
        'width': int(d['image_width']),
        'height': int(d['image_height']),
        'model': d.get('distortion_model', 'plumb_bob'),
    }


def undistorter_from_info(info, process_width):
    return Undistorter(info['K'], info['D'], info['P'], info['width'], info['height'], process_width,
                       info.get('model', 'plumb_bob'))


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
    return Homography(H, d['process_width'], d['process_height'], d.get('calibrated', True),
                      d.get('rectified', False))


def save_homography(path, H, width, height, image_points=None, ground_points=None,
                    calibrated=True, note='', rectified=False):
    d = {
        'process_width': int(width),
        'process_height': int(height),
        'calibrated': bool(calibrated),
        'rectified': bool(rectified),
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
