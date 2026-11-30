"""닫힌 고리 기준선 만들기 (ROS 의존성 없음). 구현명세서 7.2 '경로 생성' 2단계.

1바퀴 기록 → 출발점 근처에서 자르기 → 이음매 섞기(SLAM 보정으로 끝점이 시작점과 어긋난 만큼을 마지막
seam_len 구간에 선형으로 나눠 빼기) → 일정 간격 재샘플 → 원형 이동평균 → 법선.
닫힌 경로는 마지막 점 다음이 첫 점이고, 배열에 첫 점을 반복해 넣지 않는다.
"""
import numpy as np
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d


def cumulative_length(pts):
    pts = np.asarray(pts, dtype=float)
    if len(pts) < 2:
        return np.zeros(len(pts))
    return np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(pts, axis=0).T))])


def lap_from_graph(nodes_xy, p0, min_lap_length):
    """보정된 그래프 노드(시간 순서) → 1바퀴 구간 (N,2) 또는 None.

    출발점 p0에서 시작해, 누적 거리가 min_lap_length 이상인 노드 중 p0에 가장 가까운 노드까지.
    그래프 노드는 지도를 그린 바로 그 위치들이라 loop closure 뒤에도 지도와 어긋나지 않는다.
    """
    pts = np.asarray(nodes_xy, dtype=float).reshape(-1, 2)
    if len(pts) < 10:
        return None
    s = cumulative_length(pts)
    cand = np.where(s >= min_lap_length)[0]
    if len(cand) == 0:
        return None
    d = np.hypot(*(pts[cand] - np.asarray(p0, dtype=float)).T)
    k = int(np.argmin(d))
    if d[k] > 1.5:                       # 출발점 근처로 돌아온 노드가 없음 → 1바퀴가 아직 그래프에 없음
        return None
    return pts[:cand[k] + 1]


def close_loop(pts, p0, search_len=2.0, seam_len=1.5, drop_last=True):
    """1바퀴 기록 점 (N,2) → 닫힌 고리 점 (M,2) (마지막 점과 첫 점이 이어짐, 중복 없음).

    drop_last=False면 첫 점과 같아진 마지막 점을 남긴다(테스트용).
    """
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    if len(pts) < 10:
        raise ValueError('기록 점이 너무 적습니다')
    s = cumulative_length(pts)
    L = s[-1]
    cand = np.where(s >= L - search_len)[0]
    d = np.hypot(*(pts[cand] - np.asarray(p0, dtype=float)).T)
    cut = int(cand[np.argmin(d)])
    pts = pts[:cut + 1].copy()
    s = cumulative_length(pts)
    L = s[-1]
    e = pts[-1] - pts[0]
    w = np.clip((s - (L - seam_len)) / seam_len, 0.0, 1.0)
    pts = pts - w[:, None] * e[None, :]
    return pts[:-1] if drop_last else pts   # 마지막 점 = 첫 점이 되었으므로 뺀다


def resample_closed(pts, ds):
    """닫힌 경로를 호 길이 기준 같은 간격으로 재샘플 → (점 (n,2), 실제 간격)."""
    pts = np.asarray(pts, dtype=float).reshape(-1, 2)
    closed = np.vstack([pts, pts[:1]])
    seg = np.hypot(*np.diff(closed, axis=0).T)
    keep = np.concatenate([[True], seg > 1e-9])
    closed = closed[keep]
    s = cumulative_length(closed)
    L = s[-1]
    if L <= 0:
        raise ValueError('경로 길이가 0입니다')
    n = max(8, int(round(L / ds)))
    st = np.arange(n) * (L / n)
    return np.stack([np.interp(st, s, closed[:, 0]), np.interp(st, s, closed[:, 1])], axis=1), L / n


def smooth_closed(pts, window_m, ds):
    """원형 이동평균. 창 = window_m / ds 개(홀수로 맞춤)."""
    pts = np.asarray(pts, dtype=float)
    half = max(0, int(round(window_m / ds)) // 2)
    if half == 0:
        return pts.copy()
    acc = np.zeros_like(pts)
    for k in range(-half, half + 1):
        acc += np.roll(pts, k, axis=0)
    return acc / (2 * half + 1)


def smooth_periodic_path(pts, ds, sigma, check_ds):
    """경로를 주기 스플라인으로 평활화하고, 조밀한 경로와 해당 곡률을 반환한다."""
    smoothed = gaussian_filter1d(pts, sigma / ds, axis=0, mode='wrap')
    closed = np.vstack([smoothed, smoothed[:1]])
    s = cumulative_length(closed)
    keep = np.r_[True, np.diff(s) > 1e-9]
    s, closed = s[keep], closed[keep]
    if len(s) < 4 or not np.array_equal(closed[0], closed[-1]):
        raise ValueError('주기 스플라인을 만들 수 없는 경로입니다')
    curve = CubicSpline(s, closed, bc_type='periodic')
    samples = np.linspace(0.0, s[-1], max(8, int(np.ceil(s[-1] / check_ds))), endpoint=False)
    dx, dy = curve(samples, 1).T
    ddx, ddy = curve(samples, 2).T
    tangent_norm = np.hypot(dx, dy)
    if np.any(tangent_norm < 1e-6):
        raise ValueError('주기 스플라인에 퇴화한 접선이 있습니다')
    kappa = (dx * ddy - dy * ddx) / tangent_norm ** 3
    return curve(samples), kappa


def tangents_closed(pts):
    pts = np.asarray(pts, dtype=float)
    t = np.roll(pts, -1, axis=0) - np.roll(pts, 1, axis=0)
    n = np.linalg.norm(t, axis=1, keepdims=True)
    n[n < 1e-12] = 1.0
    return t / n


def normals_closed(pts):
    """단위 왼쪽 법선 (+ = 진행 방향 왼쪽)."""
    t = tangents_closed(pts)
    return np.stack([-t[:, 1], t[:, 0]], axis=1)
