"""SLSQP 최소 곡률 경로 최적화 (ROS 의존성 없음). 구현명세서 7.2 '경로 생성' 4단계, 확정 결정 D4.

변수 d (각 기준점의 법선 방향 이동량, + = 왼쪽), 위치 p_i = r_i + d_i·n_i.
목적함수 (원형 인덱스): J(d) = Σ‖p_{i+1} − 2p_i + p_{i−1}‖² + w_dev·Σ d_i²
  gradient: ∂J/∂p_i = 2(Q_{i−1} − 2Q_i + Q_{i+1}),  Q_i = p_{i+1} − 2p_i + p_{i−1}
            ∂J/∂d_i = (∂J/∂p_i)·n_i + 2·w_dev·d_i
경계가 한 점으로 정해진 변수(좁은 곳, lo == hi)는 최적화 변수에서 빼고 그 값에 고정한다.

시작점: 명세서는 d0 = 0이지만, 경계 없이 푼 2차식 해를 경계 안으로 자른 값에서 시작한다.
J는 볼록 2차식이라 최적해는 같고(테스트에서 lsq_linear 해와 비교), SLSQP 반복이 약 30% 줄어든다
(합성 트랙 N=166: 97회 → 69회). 경계 없는 해는 헤시안이 순환 5대각(K = Dᵀ D, [1, −4, 6, −4, 1])이라
선형방정식 한 번으로 구한다: (K ∘ (n nᵀ) + w_dev·I) d = −Σ n ∘ (K r).
"""
import time

import numpy as np
from scipy.optimize import minimize


class _Timeout(Exception):
    pass


def second_diff(P):
    return np.roll(P, -1, axis=0) - 2.0 * P + np.roll(P, 1, axis=0)


def objective(d, ref, normals, w_dev, target=0.0):
    P = ref + d[:, None] * normals
    Q = second_diff(P)
    J = float(np.sum(Q * Q) + w_dev * np.sum((d - target) ** 2))
    G = 2.0 * (np.roll(Q, 1, axis=0) - 2.0 * Q + np.roll(Q, -1, axis=0))
    grad = np.sum(G * normals, axis=1) + 2.0 * w_dev * (d - target)
    return J, grad


def curvature_cost(P):
    Q = second_diff(np.asarray(P, dtype=float))
    return float(np.sum(Q * Q))


def unconstrained_start(ref, normals, w_dev, idx, d_base, target=0.0):
    """고정 변수는 d_base 값으로 두고, 자유 변수(idx)에 대해 경계 없는 최소점을 구한다."""
    n = len(ref)
    K = np.zeros((n, n))
    rows = np.arange(n)
    for off, coef in ((-2, 1.0), (-1, -4.0), (0, 6.0), (1, -4.0), (2, 1.0)):
        K[rows, (rows + off) % n] += coef
    H = K * (normals @ normals.T) + w_dev * np.eye(n)
    rhs = w_dev * target - np.sum(normals * (K @ ref), axis=1)
    fx = np.setdiff1d(np.arange(n), idx)
    rf = rhs[idx] - H[np.ix_(idx, fx)] @ d_base[fx] if len(fx) else rhs[idx]
    try:
        return np.linalg.solve(H[np.ix_(idx, idx)], rf)
    except np.linalg.LinAlgError:
        return np.zeros(len(idx))


def optimize_offsets(ref, normals, lo, hi, w_dev=1e-3, maxiter=200, ftol=1e-6, timeout=3.0, target=0.0):
    """→ (d (N,), info dict). info['success']가 False면 결과를 쓰지 않는다(호출 측 판단)."""
    ref = np.asarray(ref, dtype=float)
    normals = np.asarray(normals, dtype=float)
    lo = np.asarray(lo, dtype=float)
    hi = np.asarray(hi, dtype=float)
    n = len(ref)
    free = hi - lo > 1e-9
    d_base = np.where(free, 0.0, 0.5 * (lo + hi))
    idx = np.where(free)[0]
    t0 = time.monotonic()
    J0, _ = objective(np.clip(np.zeros(n), lo, hi), ref, normals, w_dev, target)
    info = {'success': False, 'message': '', 'nit': 0, 'time': 0.0, 'n_free': int(len(idx)),
            'J0': J0, 'J': J0}
    if len(idx) == 0:
        info.update(success=True, message='자유 변수 없음', time=time.monotonic() - t0)
        return d_base, info

    def unpack(z):
        d = d_base.copy()
        d[idx] = z
        return d

    def fun(z):
        J, g = objective(unpack(z), ref, normals, w_dev, target)
        return J, g[idx]

    def cb(_z):
        if time.monotonic() - t0 > timeout:
            raise _Timeout()

    z0 = np.clip(unconstrained_start(ref, normals, w_dev, idx, d_base, target), lo[idx], hi[idx])
    try:
        res = minimize(fun, z0, jac=True, method='SLSQP', bounds=list(zip(lo[idx], hi[idx])),
                       options={'maxiter': int(maxiter), 'ftol': float(ftol)}, callback=cb)
    except _Timeout:
        info.update(message=f'시간 초과 ({timeout:.1f} s)', time=time.monotonic() - t0)
        return d_base, info
    d = unpack(np.clip(res.x, lo[idx], hi[idx]))
    J, _ = objective(d, ref, normals, w_dev, target)
    info.update(success=bool(res.success), message=str(res.message), nit=int(res.nit),
                time=time.monotonic() - t0, J=J)
    return d, info
