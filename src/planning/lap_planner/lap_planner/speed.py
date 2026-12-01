"""곡률 기반 속도 프로파일 (ROS 의존성 없음). 구현명세서 7.2 '경로 생성' 6단계.

v_i = min(v_cap, sqrt(a_lat / |κ_i|)) → 원형으로 앞 방향(가속 한계)·뒤 방향(감속 한계) 패스를 반복
(명세서는 2회, 여기서는 최소 2회 후 값이 더 안 바뀔 때까지, 최대 10회) → 최솟값 v_min 이상.
"""
import numpy as np


def curvature_closed(pts):
    """세 점 외접원 곡률 (부호: 왼쪽으로 휘면 +)."""
    a = np.roll(pts, 1, axis=0)
    b = np.asarray(pts, dtype=float)
    c = np.roll(pts, -1, axis=0)
    ab, bc, ac = b - a, c - b, c - a
    cross = ab[:, 0] * ac[:, 1] - ab[:, 1] * ac[:, 0]
    den = np.linalg.norm(ab, axis=1) * np.linalg.norm(bc, axis=1) * np.linalg.norm(ac, axis=1)
    den[den < 1e-12] = np.inf
    return 2.0 * cross / den


def speed_profile(pts, ds, v_cap, a_lat, a_acc, a_dec, v_min, limits=None):
    """닫힌 경로의 목표 속도와 곡률. ds[i]는 i에서 다음 점까지의 실제 거리다."""
    kappa = curvature_closed(pts)
    v = np.minimum(v_cap, np.sqrt(a_lat / np.maximum(np.abs(kappa), 1e-6)))
    if limits is not None:
        v = np.minimum(v, limits)
    n = len(v)
    distances = np.broadcast_to(ds, (n,))
    for it in range(10):
        before = v.copy()
        for i in range(n):                             # 앞 방향: 가속 한계
            v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + 2.0 * a_acc * distances[i - 1]))
        for i in range(n - 1, -1, -1):                 # 뒤 방향: 감속 한계
            v[i] = min(v[i], np.sqrt(v[(i + 1) % n] ** 2 + 2.0 * a_dec * distances[i]))
        if it >= 1 and np.allclose(v, before, atol=1e-9):
            break
    return np.maximum(v, v_min), kappa
