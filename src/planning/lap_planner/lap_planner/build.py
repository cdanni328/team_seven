"""1바퀴 끝 경로 생성 파이프라인 (ROS 의존성 없음). 구현명세서 7.2 '경로 생성' 2~6단계.

기록 경로 → 닫힌 기준선 → 지도 통로 → SLSQP 최적화 → 여유 거리 검증 → 속도 프로파일.
실패하면 BuildError (호출 측은 FAILED 상태로 반응형 주행을 계속).
"""
import time

import numpy as np

from lap_planner.corridor import GridMap, corridor_bounds, fix_reference, verify_clearance
from lap_planner.optimizer import curvature_cost, optimize_offsets
from lap_planner.reference import close_loop, normals_closed, resample_closed, smooth_closed
from lap_planner.speed import speed_profile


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


class BuildResult:
    def __init__(self, path, speeds, kappa, info, grid=None):
        self.path = path            # (M,2) 닫힌 경로, path_ds 간격
        self.speeds = speeds        # (M,)
        self.kappa = kappa
        self.info = info
        self.grid = grid            # 경로를 만든 지도 (추종 중 '이미 아는 벽' 판정용)


def build_repeat_path(lap_xy, p0, grid: GridMap, bp: BuildParams):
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
    ref_clear = grid.clearance(ref)
    info['n_fixed'] = int(np.count_nonzero(cor['fixed']))
    info['t_corridor'] = time.monotonic() - t

    t = time.monotonic()
    d, oinfo = optimize_offsets(ref, normals, cor['lo'], cor['hi'], bp.w_dev, bp.opt_maxiter, bp.opt_ftol, bp.opt_timeout)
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
    ok, min_clear, min_slack = verify_clearance(path_opt, grid, ref, ref_clear, bp.margin, bp.verify_tol)
    info['min_clearance'] = min_clear
    info['min_slack'] = min_slack
    info['t_verify'] = time.monotonic() - t
    if not ok:
        raise BuildError(f'여유 거리 검증 실패 (최소 여유 {min_clear:.3f} m, 요구치 대비 {min_slack:+.3f} m)')

    path, pds = resample_closed(path_opt, bp.path_ds)
    speeds, kappa = speed_profile(path, pds, bp.v_cap, bp.a_lat, bp.a_acc, bp.a_dec, bp.v_min_repeat)
    info['v_min'] = float(speeds.min())
    info['v_max'] = float(speeds.max())
    info['t_total'] = time.monotonic() - t_all
    return BuildResult(path, speeds, kappa, info, grid)
