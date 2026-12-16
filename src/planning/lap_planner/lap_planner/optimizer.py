"""SLSQP 최소 곡률 경로 최적화 (ROS 의존성 없음). 구현명세서 7.2 '경로 생성' 4단계, 확정 결정 D4.

변수 d (각 기준점의 법선 방향 이동량, + = 왼쪽), 위치 p_i = r_i + d_i·n_i.
목적함수 (원형 인덱스): J(d) = Σ‖p_{i+1} − 2p_i + p_{i−1}‖² + Σ w_i·(d_i − target_i)²
  w_dev와 target은 스칼라 또는 각 기준점에 대한 배열이다.
  gradient: ∂J/∂p_i = 2(Q_{i−1} − 2Q_i + Q_{i+1}),  Q_i = p_{i+1} − 2p_i + p_{i−1}
            ∂J/∂d_i = (∂J/∂p_i)·n_i + 2·w_i·(d_i − target_i)
경계가 한 점으로 정해진 변수(좁은 곳, lo == hi)는 최적화 변수에서 빼고 그 값에 고정한다.

시작점: 명세서는 d0 = 0이지만, 경계 없이 푼 2차식 해를 경계 안으로 자른 값에서 시작한다.
J는 볼록 2차식이라 최적해는 같고(테스트에서 lsq_linear 해와 비교), SLSQP 반복이 약 30% 줄어든다
(합성 트랙 N=166: 97회 → 69회). 경계 없는 해는 헤시안이 순환 5대각(K = Dᵀ D, [1, −4, 6, −4, 1])이라
선형방정식 한 번으로 구한다: (K ∘ (n nᵀ) + diag(w)) d = w ∘ target − Σ n ∘ (K r).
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
    J = float(np.sum(Q * Q) + np.sum(w_dev * (d - target) ** 2))
    G = 2.0 * (np.roll(Q, 1, axis=0) - 2.0 * Q + np.roll(Q, -1, axis=0))
    grad = np.sum(G * normals, axis=1) + 2.0 * w_dev * (d - target)
    return J, grad


def curvature_cost(P):
    Q = second_diff(np.asarray(P, dtype=float))
    return float(np.sum(Q * Q))


def unconstrained_start(ref, normals, w_dev, idx, d_base, target=0.0, bounds=None):
    """고정 변수를 제외한 2차식 해. 회피 시에는 활성 경계까지 반영해 SLSQP 초기값을 개선한다."""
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
        h = H[np.ix_(idx, idx)]
        z = np.linalg.solve(h, rf)
        if bounds is not None:
            lo, hi = bounds
            # 자유점에 대한 해를 다시 구하고, 경계 안쪽으로 이동하면 비용이 줄어드는 점은 해제한다.
            # 짧은 로컬 구간에서만 사용한다. 수렴 여부와 무관하게 최종 판정은 SLSQP가 한다.
            for _ in range(10):
                z = np.clip(z, lo, hi)
                grad = h @ z - rf
                active = ((z == lo) & (grad >= 0)) | ((z == hi) & (grad <= 0))
                free = ~active
                if not np.any(free) or np.max(np.abs(grad[free])) < 1e-9:
                    break
                z[free] -= np.linalg.solve(h[np.ix_(free, free)], grad[free])
        return z
    except np.linalg.LinAlgError:
        return np.zeros(len(idx))


def optimize_offsets(ref, normals, lo, hi, w_dev=1e-3, maxiter=200, ftol=1e-6, timeout=3.0, target=0.0,
                     warm_start_bounds=False, curvature_limit=None):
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

    bounds = (lo[idx], hi[idx]) if warm_start_bounds else None
    z0 = np.clip(unconstrained_start(ref, normals, w_dev, idx, d_base, target, bounds), lo[idx], hi[idx])
    constraints = ()
    if curvature_limit is not None:
        # Open planning window has fixed padding at both ends. A curvature
        # constraint depends only on three adjacent waypoint offsets.
        row = np.arange(1, n - 1)
        triplets = row[:, None] + np.array([-1, 0, 1])
        triplets = triplets[np.any(free[triplets] | (abs(d_base[triplets]) > 1e-6), axis=1)]
        rows = np.arange(len(triplets))
        def curvature_data(z, derivative=False):
            path = ref + unpack(z)[:, None] * normals
            left, mid, right = triplets.T
            ab, bc = path[mid] - path[left], path[right] - path[mid]
            ac = ab + bc
            ab2, bc2, ac2 = (np.maximum(np.sum(a*a, axis=1), 1e-12) for a in (ab, bc, ac))
            scale = 2. / np.sqrt(ab2 * bc2 * ac2)
            k = scale * np.cross(ab, bc)
            if not derivative:
                return np.r_[curvature_limit - k, curvature_limit + k]
            jac = np.zeros((len(rows), n))
            for col, u, v in ((left, -1, 0), (mid, 1, -1), (right, 0, 1)):
                direction = normals[col]
                dcross = u * np.cross(direction, bc) + v * np.cross(ab, direction)
                dlog = np.sum(direction * (u*ab/ab2[:, None] + v*bc/bc2[:, None]
                                           + (u+v)*ac/ac2[:, None]), axis=1)
                jac[rows, col] = scale * dcross - k * dlog
            return np.vstack((-jac[:, idx], jac[:, idx]))
        if len(rows):
            constraints = ({'type': 'ineq', 'fun': curvature_data,
                            'jac': lambda z: curvature_data(z, derivative=True)},)
    try:
        res = minimize(fun, z0, jac=True, method='SLSQP', bounds=list(zip(lo[idx], hi[idx])), constraints=constraints,
                       options={'maxiter': int(maxiter), 'ftol': float(ftol)}, callback=cb)
    except _Timeout:
        info.update(message=f'시간 초과 ({timeout:.1f} s)', time=time.monotonic() - t0)
        return d_base, info
    d = unpack(np.clip(res.x, lo[idx], hi[idx]))
    J, _ = objective(d, ref, normals, w_dev, target)
    info.update(success=bool(res.success), message=str(res.message), nit=int(res.nit),
                time=time.monotonic() - t0, J=J)
    return d, info
