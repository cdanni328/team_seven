"""1바퀴 끝 경로 생성 파이프라인 (ROS 의존성 없음). 구현명세서 7.2 '경로 생성' 2~6단계.

기록 경로 → 닫힌 기준선 → 지도 통로 → SLSQP 최적화 → 평활화·검증 → 속도 프로파일.
실패하면 BuildError (호출 측은 FAILED 상태로 반응형 주행을 계속).
"""
import time

import numpy as np

from lap_planner.corridor import GridMap, corridor_bounds, fix_reference, verify_clearance
from lap_planner.optimizer import curvature_cost, optimize_offsets
from lap_planner.reference import (
    close_loop, normals_closed, resample_closed, smooth_closed, smooth_periodic_path,
)
from lap_planner.speed import curvature_closed, speed_profile


class BuildError(Exception):
    pass


class BuildParams:
    def __init__(self, **kw):
        self.search_len = 2.0          # 출발점 근처에서 자를 때 볼 마지막 구간 [m]
        self.seam_len = 1.5
        self.opt_ds = 0.2
        self.smooth_window = 0.6
        self.fix_search = 0.3
        self.car_half_width = 0.15
        self.safety_margin = 0.10
        self.max_corridor = 1.5
        self.w_dev = 1e-3
        self.opt_maxiter = 200
        self.opt_ftol = 1e-6
        self.opt_timeout = 3.0
        self.verify_tol = 0.02
        self.path_ds = 0.1             # 추종용 최종 경로 간격 [m]
        self.wheelbase = 0.33
        self.max_steer = 0.4
        self.v_cap = 1.5
        self.a_lat = 3.0
        self.a_acc = 2.0
        self.a_dec = 3.0
        self.v_min_repeat = 0.8
        for k, v in kw.items():
            if not hasattr(self, k):
                raise ValueError(f'모르는 파라미터: {k}')
            setattr(self, k, v)

    @property
    def margin(self):
        return self.car_half_width + self.safety_margin


# lap_planner_node와 build_course가 같은 ROS 파라미터 이름·기본값으로 BuildParams를 만들게 한다.
BUILD_PARAM_DEFAULTS = {
    'seam_len': 1.5, 'opt_ds': 0.2, 'car_half_width': 0.15, 'safety_margin': 0.10,
    'wheelbase': 0.33, 'max_steer': 0.4, 'max_corridor': 1.5, 'w_dev': 0.001, 'opt_timeout': 3.0,
    'v_cap': 1.5, 'a_lat': 3.0, 'a_acc': 2.0, 'a_dec': 3.0, 'v_min_repeat': 0.8,
}


def build_params_from(get):
    """get(name, default) -> float 로 ROS 파라미터를 읽어 BuildParams를 만든다."""
    return BuildParams(**{k: float(get(k, v)) for k, v in BUILD_PARAM_DEFAULTS.items()})


class BuildResult:
    def __init__(self, path, speeds, kappa, info, grid=None):
        self.path = path            # (M,2) 닫힌 경로, path_ds 간격
        self.speeds = speeds        # (M,)
        self.kappa = kappa
        self.info = info
        self.grid = grid            # 경로를 만든 지도 (추종 중 '이미 아는 벽' 판정용)


def _select_path(path_opt, grid, ref, ref_clear, bp):
    sampled, ds = resample_closed(path_opt, bp.path_ds)
    check_ds = min(grid.res / 2.0, bp.path_ds / 4.0)
    curvature_limit = np.tan(bp.max_steer) / bp.wheelbase
    for sigma in (0.20, 0.10, 0.0):
        if sigma > 0:
            try:
                candidate, dense_kappa = smooth_periodic_path(sampled, ds, sigma, check_ds)
            except ValueError:
                continue
            if np.max(np.abs(dense_kappa)) > curvature_limit:
                continue
            path, _ = resample_closed(candidate, bp.path_ds)
        else:
            candidate, path = path_opt, sampled
        peak = float(np.max(np.abs(curvature_closed(path))))
        if peak > curvature_limit:
            continue

        # 스플라인과 추종기가 사용하는 절선 모두 같은 여유 거리 기준을 적용한다.
        checks = [
            verify_clearance(points, grid, ref, ref_clear, bp.margin, bp.verify_tol, ds=check_ds)
            for points in (candidate, path)
        ]
        if all(ok for ok, _, _ in checks):
            return path, {
                'smoothing_sigma': sigma,
                'min_clearance': min(clearance for _, clearance, _ in checks),
                'min_slack': min(slack for _, _, slack in checks),
                'max_curvature': peak,
            }
    raise BuildError('조향 한계와 여유 거리 조건을 함께 만족하는 경로가 없음')


def build_repeat_path(lap_xy, p0, grid: GridMap, bp: BuildParams, start_xy=None, centerline=False):
    info = {}
    t_all = time.monotonic()

    t = time.monotonic()
    try:
        ref = close_loop(lap_xy, p0, bp.search_len, bp.seam_len)
        ref, ds = resample_closed(ref, bp.opt_ds)
        ref = smooth_closed(ref, bp.smooth_window, ds)
    except ValueError as e:
        raise BuildError(f'기준선 생성 실패: {e}') from e
    normals = normals_closed(ref)
    info['n_ref'] = len(ref)
    info['lap_length'] = float(len(ref) * ds)
    info['t_reference'] = time.monotonic() - t

    t = time.monotonic()
    try:
        ref, n_moved = fix_reference(ref, normals, grid, bp.fix_search)
    except ValueError as e:
        raise BuildError(f'기준점 보정 실패: {e}') from e
    if n_moved:
        normals = normals_closed(ref)
    info['n_moved'] = n_moved
    cor = corridor_bounds(ref, normals, grid, bp.margin, bp.max_corridor)
    if start_xy is not None:
        # 정지 출발 때도 기록한 진행 방향으로 경로에 진입하도록 출발선 양쪽을 고정한다.
        start_idx = int(np.argmin(np.linalg.norm(ref - start_xy, axis=1)))
        count = max(1, int(bp.wheelbase / ds))
        entry = (start_idx + np.arange(-count, count + 1)) % len(ref)
        if np.any(cor['lo'][entry] > 0) or np.any(cor['hi'][entry] < 0):
            raise BuildError('수동 출발 궤적에서 차량 여유 거리를 확보할 수 없음')
        cor['lo'][entry] = cor['hi'][entry] = 0.0
        cor['fixed'][entry] = True
    ref_clear = grid.clearance(ref)
    info['n_fixed'] = int(np.count_nonzero(cor['fixed']))
    info['t_corridor'] = time.monotonic() - t

    t = time.monotonic()
    target = np.clip((cor['w_left'] - cor['w_right']) / 2, cor['lo'], cor['hi']) if centerline else 0.0
    weight = max(bp.w_dev, 0.02) if centerline else bp.w_dev
    d, oinfo = optimize_offsets(ref, normals, cor['lo'], cor['hi'], weight, bp.opt_maxiter,
                                bp.opt_ftol, bp.opt_timeout, target=target)
    info['opt'] = oinfo
    info['t_optimize'] = time.monotonic() - t
    used_reference = False
    if not oinfo['success']:
        ok_ref, _, _ = verify_clearance(ref, grid, ref, ref_clear, bp.margin, bp.verify_tol)
        if not ok_ref:
            raise BuildError(f'최적화 실패({oinfo["message"]})이고 기준선도 여유 거리 조건을 못 지킴')
        d = np.zeros(len(ref))
        used_reference = True
    info['used_reference'] = used_reference
    path_opt = ref + d[:, None] * normals
    info['curv_ref'] = curvature_cost(ref)
    info['curv_opt'] = curvature_cost(path_opt)

    t = time.monotonic()
    path, validation = _select_path(path_opt, grid, ref, ref_clear, bp)
    info.update(validation)
    info['t_verify'] = time.monotonic() - t

    pds = np.linalg.norm(np.roll(path, -1, axis=0) - path, axis=1)
    speeds, kappa = speed_profile(path, pds, bp.v_cap, bp.a_lat, bp.a_acc, bp.a_dec, bp.v_min_repeat)
    info['v_min'] = float(speeds.min())
    info['v_max'] = float(speeds.max())
    info['t_total'] = time.monotonic() - t_all
    return BuildResult(path, speeds, kappa, info, grid)
