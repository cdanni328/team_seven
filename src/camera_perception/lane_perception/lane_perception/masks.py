"""차선 마스크 백엔드 (ROS 의존성 없음).

모든 백엔드는 BGR 이미지(ROI)를 받아 같은 크기의 uint8 마스크(차선 255, 나머지 0)를 돌려준다.
- HsvMask: 노란 테이프 색 분할 (기본, 구현명세서 6.1)
- YoloMask: YOLO-seg (구현명세서 6.2, P7 단계에서 추가)
"""
import cv2
import numpy as np


class MaskBackend:
    def __call__(self, bgr):
        raise NotImplementedError


class HsvMask(MaskBackend):
    """OpenCV HSV (H 0~179) 범위로 노란색만 남긴다.

    주황 박스(H 약 5~17)를 거르기 위해 h_min을 18 이상으로 둔다.
    """

    def __init__(self, h_min=18, h_max=35, s_min=80, s_max=255, v_min=80, v_max=255,
                 open_kernel=3, close_kernel=5):
        self.lo = np.array([h_min, s_min, v_min], dtype=np.uint8)
        self.hi = np.array([h_max, s_max, v_max], dtype=np.uint8)
        self.k_open = np.ones((open_kernel, open_kernel), np.uint8) if open_kernel > 1 else None
        self.k_close = np.ones((close_kernel, close_kernel), np.uint8) if close_kernel > 1 else None

    def __call__(self, bgr):
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        m = cv2.inRange(hsv, self.lo, self.hi)
        if self.k_open is not None:
            m = cv2.morphologyEx(m, cv2.MORPH_OPEN, self.k_open)
        if self.k_close is not None:
            m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, self.k_close)
        return m


def make_backend(name, **hsv_params):
    name = str(name).lower()
    if name == 'hsv':
        return HsvMask(**hsv_params)
    if name == 'yolo':
        raise NotImplementedError(
            'YOLO-seg 백엔드는 구현명세서 6.2 (P7, HSV가 실차에서 동작한 뒤) 단계에서 추가한다. '
            '지금은 mask_backend: hsv 를 쓴다')
    raise ValueError(f'모르는 mask_backend: {name} (hsv / yolo)')
