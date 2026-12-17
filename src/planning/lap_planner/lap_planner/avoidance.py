"""SLSQP detours on a saved course, with the original line outside the detour."""
import copy
import itertools
from collections import Counter
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.spatial import cKDTree

from lap_planner.corridor import corridor_bounds
from lap_planner.optimizer import optimize_offsets
from lap_planner.reference import normals_closed
from lap_planner.speed import curvature_closed, speed_profile
from lap_planner.tracker import PathTracker, wrap_angle


def segment_points(path, indices, steps=9):
    """indices에서 다음 점까지의 절선을 steps개로 나눈 점들 (추종기가 실제로 따라가는 선분)."""
    a, b = path[indices], path[(indices + 1) % len(path)]
    fractions = np.linspace(0., 1., steps)
    return (a[:, None] + fractions[None, :, None] * (b - a)[:, None]).reshape(-1, 2)


def body_points(path, indices, rear, front, half, steps=5):
    """indices에서 다음 점까지 뒷축이 지나갈 때 차체 사각형(뒷축 기준 -rear ~ +front, 폭 ±half)의 모서리·앞 중앙·옆
    중간 점들. 경로는 뒷축이 따라가므로 코너에서는 앞부분이 경로 바깥으로 휘어 나간다 (오버행 0.4 m, 반경 0.8 m에서 약 0.1 m)."""
    a, b = path[indices], path[(indices + 1) % len(path)]
    seg = b - a
    t = seg / np.maximum(np.linalg.norm(seg, axis=1, keepdims=True), 1e-9)
    n = np.column_stack((-t[:, 1], t[:, 0]))
    fractions = np.linspace(0., 1., steps)
    centers = a[:, None] + fractions[None, :, None] * seg[:, None]
    offsets = [(front, half), (front, -half), (front, 0.), (-rear, half), (-rear, -half),
               (0.5 * (front - rear), half), (0.5 * (front - rear), -half)]
    pts = [centers + u * t[:, None] + v * n[:, None] for u, v in offsets]
    return np.concatenate(pts, axis=1).reshape(-1, 2)


def handover(src, dst, keep_active):
    """추종기를 바꿀 때 활성 상태와 직전 위치를 넘긴다. keep_active가 아니면 dst는 재진입 조건부터 다시 확인한다."""
    active = bool(keep_active and src.active)
    dst.active = active
    dst.healthy_since = src.healthy_since if active else None
    dst.last_xy = src.last_xy          # 위치 점프 판정이 옛 위치와 비교하지 않게
    if active:
        dst.reason = '정상'


class LocalAvoidance:
    """저장 코스 위 회피. update()가 따라갈 경로와 상태를 알려 준다.

    상태  clear   경로 앞에 지도 밖 물체가 없음 (원래 경로)
          detour  검증된 SQP 회피 경로를 따라감
          blocked 경로 앞이 막혔는데 쓸 수 있는 회피 경로가 아직 없음. 따라갈 경로는 그대로 두고
                  block_distance(그 경로를 따라 막힌 곳까지 거리)와 obstacle_end_s(원래 경로 기준 물체 끝)를
                  채운다. 호출 측은 정지 거리를 판단하고, 여기서 계속 다시 계획한다.
    """

    def __init__(self, base, grid, params, lookahead=3.5, leads=(1.5, 1.2, 1.8, 2.2),
                 accept_lateral=0.20, curvature_ratio=1.0, detour_speed=1.0, detour_l1=0.3,
                 obstacle_margin=0.15, wall_margin=None, cell_pad=0.04, block_margin=None, obstacle_depth=0.0,
                 rejoin_distance=1.8, body=None, cluster_gap=0.5, opt_timeout=0.15, detour_speed_ratio=None,
                 accept_heading_deg=15.0, corner_extension=0.0):
        """lookahead: 경로 앞 이 거리 안의 미지 물체로 회피를 계획한다 [m].
        leads: 회피 경로가 가장 가까운 물체보다 이만큼 앞에서부터 휘기 시작한다 [m], 차례로 시도한다. 물체보다
        훨씬 앞의 코너까지 회피 구간에 넣으면 조향 한계를 넘어 계획이 실패한다 (track_1202 첫 코너 뒤 박스).
        accept_lateral: 회피 경로를 적용할 때 현재 위치와 그 경로 사이 최대 횡오차 [m].
        accept_heading_deg: 비동기 계산이 끝난 시점의 차량과 경로 사이 최대 방향 오차 [도].
        curvature_ratio: 회피 경로 곡률 상한 = 이 비율 × 조향 한계 곡률. 0.7로 두면 위 왼쪽 코너 앞 박스는
        어느 위치에서도 회피 경로를 만들지 못했다.
        detour_speed: 회피 구간 최고속도 [m/s].
        detour_speed_ratio: 주면 회피 속도 상한을 원래 코스 최고속도의 이 비율로 설정한다.
        detour_l1: 회피 경로 추종의 L1 전방 주시 거리 기본값·최솟값 [m]. 원래 0.5 m면 반경 0.8 m S자에서
        안쪽으로 약 0.1~0.2 m 파고들어 박스에 닿았다. 0.3 m면 횡오차가 절반으로 준다.
        obstacle_margin / wall_margin: 회피 경로와 물체 / 벽 사이 여유 = 차 반폭 + 이 값 [m]. wall_margin이 None이면
        경로 생성 여유(params.margin). 필요한 틈 ≈ (반폭 + obstacle_margin + cell_pad) + (반폭 + wall_margin).
        cell_pad: 계획할 때만 물체 쪽에 더하는 여유 (스캔 점이 한 칸씩 흔들려도 다음 검사에서 버리지 않게) [m].
        block_margin: 회피 경로를 막혔다고 보고 버리는 거리 = 차 반폭 + 이 값 [m]. None이면 추종기 obstacle_margin.
        계획 여유(반폭 + obstacle_margin + cell_pad)보다 충분히 작아야, 다가가며 물체 옆면이 더 보이거나 스캔 점이
        한 칸 흔들려도 방금 만든 경로를 버리지 않는다 (차이 4 cm면 계속 버리고 다시 계획하다 멈췄다).
        obstacle_depth: 보이는 면 뒤(진행 방향)로 물체가 이만큼 더 있다고 보고 계획한다 [m]. 다가갈 때는 박스 앞면만
        보여서, 0.28 m 박스에서 회피 경로가 박스를 다 지나기 전에 돌아오며 뒤 모서리에 0.2 m까지 붙었다.
        rejoin_distance: 물체(보이지 않는 깊이 포함) 끝에서 원래 경로로 다시 붙기까지의 회피 구간 길이 [m]. 코너 입구
        박스에서 1.8 m면 다시 붙는 이음매의 곡률이 조향 한계를 넘었다.
        body: (뒷축에서 차 뒤끝, 앞끝) [m]. 주면 바뀐 구간에서 차체 모서리와 벽·물체 사이가 각각
        wall_margin / obstacle_margin 이상인지도 본다 (경로 점만 보면 코너에서 앞부분이 벽에 닿는 경로를 만들었다).
        cluster_gap: 진행 방향으로 이보다 떨어진 물체는 다른 묶음으로 보고 피할 방향을 따로 정한다 [m].
        opt_timeout: 최적화 한 번의 시간 한도 [s]. PC에서 30~35 ms라 0.15 s면 느린 Jetson에서 시간 초과로 실패할 수 있다."""
        self.base = base
        self.grid = grid
        self.params = params
        self.corner_extension = corner_extension
        self.lookahead = min(lookahead, base.L / 3)
        self.leads = tuple(leads)
        self.accept_lateral = accept_lateral
        self.accept_heading_deg = accept_heading_deg
        self.curvature_limit = curvature_ratio * np.tan(params.max_steer) / params.wheelbase
        self.detour_speed = detour_speed
        if detour_speed_ratio is not None:
            if not 0.0 < detour_speed_ratio <= 1.0:
                raise ValueError('detour_speed_ratio는 0보다 크고 1 이하여야 합니다')
            self.detour_speed = detour_speed_ratio * float(base.v.max())
        self.detour_params = copy.copy(base.p)
        self.detour_params.q_l1 = self.detour_params.l1_min = detour_l1
        self.normals = normals_closed(base.P)
        self.wall_margin = params.margin if wall_margin is None else params.car_half_width + wall_margin
        self.corridor = corridor_bounds(base.P, self.normals, grid, self.wall_margin, params.max_corridor)
        self.tree = cKDTree(base.P)
        self.clearance = params.car_half_width + obstacle_margin
        self.cell_pad = cell_pad
        self.obstacle_depth = obstacle_depth
        self.rejoin_distance = rejoin_distance
        self.body = body
        self.cluster_gap = cluster_gap
        self.opt_timeout = opt_timeout
        self.block_limit = params.car_half_width + (base.p.obstacle_margin if block_margin is None else block_margin)
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.pending_obstacle_end_s = None
        self.failed_obstacle_end_s = None
        self.detour = None
        self.entry_s = self.exit_distance = 0.0
        self.retry_after = 0.0
        self.block_distance = None
        self.obstacle_end_s = None
        self.last_failure = ''          # 마지막 계획 실패 이유 (lead·방향별 집계, 로그용)
        self.failure_note = None        # update가 새 계획 실패·거절을 알게 되면 그 설명 (호출 측이 읽고 지운다)

    def close(self):
        self.executor.shutdown(wait=True, cancel_futures=True)

    def reset(self):
        if self.future is not None:
            self.future.cancel()
            self.future = None
        self.detour = None
        self.retry_after = 0.0

    def station(self, xy):
        """원래 경로 기준 (진행 거리, 횡오차, 경로 방향). 인덱스 기억 없이 전체에서 찾는다."""
        _, nearest = self.tree.query(xy)
        return self.base.project(xy, int(nearest))

    def update(self, now, xy, scan, yaw=None):
        """→ (따라갈 추종기, 상태 'clear' / 'detour' / 'blocked').
        xy와 yaw는 지도 좌표의 뒷축 위치와 방향 [rad]. scan은 같은 좌표계의 스캔 점 (N,2)."""
        self.failed_obstacle_end_s = None
        base = self.base
        station, _, _ = self.station(xy)
        self.block_distance = self.obstacle_end_s = None
        if self.detour is not None:
            progress = (station - self.entry_s + base.L / 2) % base.L - base.L / 2
            if progress >= self.exit_distance:
                detour, self.detour = self.detour, None
                base.idx = None
                handover(detour, base, True)
        follow = self.detour or base
        # 이미 아는 벽 점 거르기는 추종기와 같은 지도(경로 생성용, 팽창 포함)로 한다. 회피용 지도는 팽창을 뺄 수 있다
        known = base.known_clearance or self.grid.clearance
        points = scan[known(scan) > base.p.obstacle_known_tol]
        self.observed_points = points
        self.blocking_points = points[:0]
        distance, idx = self.tree.query(points) if len(points) else (np.empty(0), np.empty(0, int))
        ahead = (base.s[idx] - station) % base.L
        hit = (distance < self.params.margin) & (ahead < self.lookahead)

        if self.future is not None and self.future.done():
            result = self.future.result()
            self.future = None
            if result is None:
                self.failure_note = f'SQP 실패 ({self.last_failure})'
            else:
                path, speeds, entry, exit_distance = result
                candidate = PathTracker(path, speeds, self.detour_params, base.known_clearance,
                                        base.steering_lookup)
                _, lateral, heading = candidate.project(xy, candidate.nearest(xy))
                angle = 0. if yaw is None else np.degrees(wrap_angle(yaw - heading))
                if not (abs(lateral) < self.accept_lateral and abs(angle) <= self.accept_heading_deg):
                    self.failure_note = f'SQP 재계획: 진입 횡오차 {lateral:+.2f} m, 방향 오차 {angle:+.1f}°'
                elif self.blocking(candidate, xy, points)[0] is None:
                    handover(follow, candidate, True)
                    self.detour, self.entry_s, self.exit_distance = candidate, entry, exit_distance
                    return candidate, 'detour'
                else:
                    self.failure_note = 'SQP 경로 버림: 새 스캔에서 회피 경로도 막힘'
            self.failed_obstacle_end_s = self.pending_obstacle_end_s

        if self.detour is not None:
            block, near = self.blocking(self.detour, xy, points)
            if block is None:
                return self.detour, 'detour'
            hit = hit | near                 # 회피 경로를 막은 점도 다시 계획에 넣는다
        elif np.count_nonzero(hit) < base.p.obstacle_min_points:
            return base, 'clear'
        else:
            block = float(np.min(ahead[hit]))
        self.blocking_points = points[hit]
        self.block_distance = block
        self.obstacle_end_s = float((station + np.max(ahead[hit])) % base.L) if np.any(hit) else None
        if self.future is None and now >= self.retry_after and np.any(hit):
            # Include the sides of the object and the surrounding returns in
            # validation, even when only part of the object intersects the line.
            pose = None if yaw is None else (xy[0], xy[1], yaw)
            # 계산 중 이동할 수 있으므로 완료 후 추가로 기다리지 않는다. 한 스캔 주기마다 최대 한 번.
            self.retry_after = now + 0.05
            self.pending_obstacle_end_s = self.obstacle_end_s
            self.future = self.executor.submit(self.plan, station, points, idx, ahead, hit, pose)
        return follow, 'blocked'

    def blocking(self, tracker, xy, points):
        """경로 앞 lookahead 안에서 지도 밖 물체가 차 반폭 + obstacle_margin(추종기 장애물 판정과 같은 값)보다
        가까운 첫 지점까지 거리 → (거리 또는 None, 그 경로를 막는 점 마스크). 계획 때 요구한 여유(self.clearance)
        보다 작게 두어, 다가가며 물체가 더 보이는 정도로는 회피 경로를 버리지 않는다."""
        if not len(points):
            return None, np.zeros(0, bool)
        station, _, _ = tracker.project(xy, tracker.nearest(xy))
        offsets = np.arange(0., self.lookahead, 0.05)
        samples = np.array([tracker.point_at(station + d) for d in offsets])
        limit = self.block_limit
        gap, _ = cKDTree(points).query(samples)
        near = cKDTree(samples).query(points)[0] < limit
        first = np.flatnonzero(gap < limit)
        return (float(offsets[first[0]]) if len(first) else None), near

    def blocked(self, tracker, xy, points):
        return self.blocking(tracker, xy, points)[0] is not None

    def _add_hidden_depth(self, station, points, indices, ahead, hit):
        """경로 가까이(0.65 m 안) 보이는 물체 점을 경로 진행 방향으로 obstacle_depth까지 복사해 보이지 않는 뒷부분을
        만든다. 경로 방향 오프셋만 늘리면 코너에서는 법선이 모여 실제 거리가 더 가까워지므로(D 박스 뒤 모서리에
        0.15 m), 점으로 넣어 오프셋 경계와 실제 거리 검증 모두에 들어가게 한다."""
        base = self.base
        near = (ahead < self.lookahead) & (np.linalg.norm(points - base.P[indices], axis=1) < 0.65)
        if not np.any(near):
            return points, indices, ahead, hit
        tangent = np.column_stack((self.normals[indices[near], 1], -self.normals[indices[near], 0]))
        shifts = np.arange(0.05, self.obstacle_depth + 1e-9, 0.05)
        hidden = (points[near][:, None, :] + shifts[None, :, None] * tangent[:, None, :]).reshape(-1, 2)
        _, hidden_idx = self.tree.query(hidden)
        points = np.vstack((points, hidden))
        indices = np.concatenate((indices, hidden_idx))
        ahead = np.concatenate((ahead, (base.s[hidden_idx] - station) % base.L))
        hit = np.concatenate((hit, np.repeat(hit[near], len(shifts))))
        return points, indices, ahead, hit

    def _entry_offsets(self, station, pose):
        """뒷축을 지나는 진행 직선과 기준점 법선의 교점으로 진입 선분을 고정한다."""
        x, y, yaw = pose
        forward = np.array([np.cos(yaw), np.sin(yaw)])
        left = np.array([-forward[1], forward[0]])
        # 곡선에서 차량이 기준선 옆에 있으면 기준선 투영 구간과 교점 구간이 다를 수 있다.
        idx = (np.searchsorted(self.base.s, station) + np.arange(-2, 3)) % len(self.base.P)
        delta = self.base.P[idx] - (x, y)
        denom = self.normals[idx] @ left
        offsets = -(delta @ left) / np.where(denom > 1e-6, denom, np.nan)
        along = (delta + offsets[:, None] * self.normals[idx]) @ forward
        # 뒷축이 꼭짓점 위라면 투영 시 앞뒤 어느 선분이 선택돼도 방향이 같아야 한다.
        pairs = np.flatnonzero((along[:-1] <= 1e-8) & (along[1:] >= -1e-8))
        if not len(pairs) or pairs[-1] - pairs[0] > 1:
            return None
        pair = slice(pairs[0], pairs[-1] + 2)
        return idx[pair], offsets[pair]

    def _starts(self, nearest):
        """차량 자세가 없는 오프라인 호출에서만 기존 회피 시작 거리들을 시도한다."""
        tried = set()
        for lead in self.leads:
            start = max(0.23, nearest - lead)
            if round(start, 2) not in tried:
                tried.add(round(start, 2))
                yield start

    def plan(self, station, points, indices, ahead, hit, pose=None):
        """회피 경로 → (경로, 속도, 진입 위치, 회피 구간 길이) 또는 None.
        장애물 묶음마다 좌우 통로의 중앙을 목표로 한다. 검증된 후보 중 최소 여유가 가장 큰
        경로를 고르고, 여유가 같으면 장애물 옆에서 통로 중앙에 더 가까운 경로를 고른다."""
        base = self.base
        entry = self._entry_offsets(station, pose) if pose is not None else None
        if pose is not None and entry is None:
            self.last_failure = '현재 자세에서 전진 진입 불가'
            return None
        if self.obstacle_depth > 0:
            points, indices, ahead, hit = self._add_hidden_depth(station, points, indices, ahead, hit)
        distance = (base.s - station) % base.L
        end = min(float(ahead[hit].max()) + self.obstacle_depth + self.rejoin_distance, base.L * 0.45)
        # Each observed point excludes a disk around itself. Intersect that
        # disk with each waypoint's normal to obtain its actual lateral bounds.
        planning_clearance = self.clearance + self.cell_pad
        nearby = (ahead >= max(0., ahead[hit].min() - 0.35)) & (ahead <= ahead[hit].max() + 0.35)
        nearby &= np.linalg.norm(points - base.P[indices], axis=1) < 0.65
        if not np.any(nearby):
            self.last_failure = '회피할 장애물 단면 없음'
            return None
        obstacle_delta = points[nearby][None, :, :] - base.P[:, None, :]
        tangents = np.column_stack((self.normals[:, 1], -self.normals[:, 0]))
        longitudinal = np.einsum('nmd,nd->nm', obstacle_delta, tangents)
        lateral = np.einsum('nmd,nd->nm', obstacle_delta, self.normals)
        # Keep the constraints on the nearby portion of the route in corners
        # where the normals of two distant waypoints may reach the same point.
        covered = (np.abs(longitudinal) < planning_clearance) & (
            np.abs(distance[:, None] - ahead[nearby]) <= planning_clearance + 0.13)
        lateral_clearance = np.sqrt(np.maximum(planning_clearance ** 2 - longitudinal ** 2, 0.0))
        # 진행 방향으로 cluster_gap보다 떨어진 물체는 다른 묶음 (묶음은 최대 3개, 그 뒤는 마지막 묶음에 합친다)
        near_ahead = ahead[nearby]
        order = np.argsort(near_ahead)
        labels = np.zeros(len(near_ahead), int)
        labels[order] = np.minimum(np.cumsum(np.r_[0, np.diff(near_ahead[order]) > self.cluster_gap]), 2)
        # 장애물 단면별 양끝. 앞뒤의 원형 여유는 충돌 제약에만 쓴다.
        obs_idx = indices[nearby]
        sections, first, bins = np.unique(obs_idx, return_index=True, return_inverse=True)
        edges = lateral[obs_idx, np.arange(len(obs_idx))]
        left_edge = np.full(len(sections), -np.inf)
        right_edge = np.full(len(sections), np.inf)
        np.maximum.at(left_edge, bins, edges)
        np.minimum.at(right_edge, bins, edges)
        groups = []
        for c in range(labels.max() + 1):
            cov = covered & (labels == c)[None, :]
            groups.append((np.max(np.where(cov, lateral + lateral_clearance, -np.inf), axis=1),
                           np.min(np.where(cov, lateral - lateral_clearance, np.inf), axis=1)))
        obstacles = cKDTree(points)
        # Include two unchanged neighbours on either side for the second
        # differences at the joins, without building a whole-lap Hessian.
        # 폐곡선의 뒤쪽도 부드럽게 이어 주되 진입 선분 두 점은 고정해 앞 구간과 분리한다.
        back = min(2.5, base.L / 4) if entry is not None else 0.
        fails = Counter()
        standard_end = end
        extended_end = min(end + self.corner_extension, base.L * 0.45)
        windows = [(standard_end, False)]
        if extended_end > standard_end + base.ds_mean:
            windows.append((extended_end, True))
        for end, extended in windows:
            span = (distance <= end + 2 * base.ds_mean) | (distance >= base.L - back - 2 * base.ds_mean)
            window = np.flatnonzero(span)
            window = window[np.argsort((distance[window] + base.L / 2) % base.L)]
            region = np.flatnonzero((distance <= end + base.ds_mean) | (distance >= base.L - base.ds_mean))
            # 장애물 옆에서만 중앙 추종을 강하게 하고 진입·복귀 구간은 기존 곡률 비용을 유지한다.
            weights = np.full(len(base.P), 0.0001)
            weights[sections] = 0.06
            starts = self._starts(float(ahead[hit].min())) if entry is None else (0.,)
            for start in starts:
                movable = (distance >= start) & (distance <= end - 0.23)
                if entry is not None:
                    movable |= distance >= base.L - back
                corridor_min = np.where(movable, self.corridor['lo'], 0.)
                corridor_max = np.where(movable, self.corridor['hi'], 0.)
                if entry is not None:
                    anchors, values = entry
                    if np.any(values < corridor_min[anchors]) or np.any(values > corridor_max[anchors]):
                        self.last_failure = '현재 자세가 진입 통로 밖'
                        return None
                    corridor_min[anchors] = corridor_max[anchors] = values
                candidates = []
                for sides in itertools.product((1, -1), repeat=len(groups)):
                    lo, hi = corridor_min.copy(), corridor_max.copy()
                    for side, (need_lo, need_hi) in zip(sides, groups):
                        if side == 1:
                            lo = np.maximum(lo, need_lo)
                        else:
                            hi = np.minimum(hi, need_hi)
                    if np.any(lo > hi):
                        fails['통로 폭 부족'] += 1
                        continue
                    # 벽과 물체에 요구하는 여유가 달라 허용 오프셋의 중점은 실제 틈의 중앙과 다르다.
                    pass_left = np.asarray(sides)[labels[first]] > 0
                    left = np.where(pass_left, self.corridor['w_left'][sections], right_edge)
                    right = np.where(pass_left, left_edge, -self.corridor['w_right'][sections])
                    center = (left + right) / 2
                    target = np.zeros(len(base.P))
                    target[sections] = np.clip(center, lo[sections], hi[sections])
                    if extended:
                        # Carry the selected lateral target through the corner. The entry
                        # segment remains pinned to the current position and heading.
                        order = np.argsort(distance[sections])
                        stations = distance[sections][order]
                        values = target[sections][order]
                        reach = self.corner_extension
                        knots = np.r_[stations[0]-reach, stations[0]-.5*reach,
                                      stations, stations[-1]+.5*reach, stations[-1]+reach]
                        offsets_goal = np.r_[0., values[0], values, values[-1], 0.]
                        target = np.interp(distance, knots, offsets_goal, left=0., right=0.)
                        weights = np.where(abs(target) > 1e-6, 0.06, 0.0001)
                    for local in self._detour_offsets(window, lo, hi, weights, target, fails, extended):
                        offsets = np.zeros(len(base.P))
                        offsets[window] = local
                        path = base.P + offsets[:, None] * self.normals
                        reason, clearance = self._check_path(path, offsets, region, obstacles)
                        if reason:
                            fails[reason] += 1
                            continue
                        error = np.mean(np.abs(offsets[sections] - center))
                        candidates.append((clearance, error, path))
                if candidates:
                    _, _, path = min(candidates, key=lambda c: (-c[0], c[1]))
                    ds = np.linalg.norm(np.roll(path, -1, axis=0) - path, axis=1)
                    in_detour = (distance <= end) | (distance >= base.L - base.ds_mean)
                    limits = np.where(in_detour, np.minimum(base.v, self.detour_speed), base.v)
                    speeds, _ = speed_profile(path, ds, float(base.v.max()), self.params.a_lat,
                                              self.params.a_acc, self.params.a_dec, 0., limits=limits)
                    self.last_failure = ''
                    return path, speeds, station, end
        self.last_failure = ', '.join(f'{k} {v}' for k, v in fails.items()) or '시도 없음'
        return None

    def _detour_offsets(self, window, lo, hi, weights, target, fails, extended=False):
        """같은 통로에서 중앙 목표 해와 최소 곡률 해 사이도 검사한다.
        코너에서는 중앙을 노리면 차 앞 모서리가 바깥 벽에 더 가까워질 수 있다."""
        solutions = []
        for weight, goal in ((weights[window], target[window]), (0.0001, 0.)):
            local, info = optimize_offsets(self.base.P[window], self.normals[window], lo[window], hi[window],
                                           w_dev=weight, target=goal, maxiter=140, timeout=self.opt_timeout,
                                           warm_start_bounds=True,
                                           curvature_limit=self.curvature_limit * 0.995 if extended else None)
            if not info['success']:
                reason = '최적화 시간 초과' if info['message'].startswith('시간 초과') else '최적화 실패'
                fails[reason] += 1
                continue
            solutions.append(local)
            yield local
        if len(solutions) == 2:
            centered, smooth = solutions
            if np.max(np.abs(centered - smooth)) > 0.01:
                for fraction in (0.75, 0.50, 0.25):
                    yield smooth + fraction * (centered - smooth)

    def _check_path(self, path, offsets, region, obstacles):
        """기존 곡률·여유 제약을 모두 검사하고 통과한 경로의 최소 여유를 반환한다."""
        moved = np.abs(offsets) > 1e-6
        if not np.any(moved):
            return '우회 이동 없음', None
        # 원래 코스의 좁은 구간은 다시 검사하지 않고 바뀐 점과 이음매를 본다.
        joined = np.flatnonzero(moved | np.roll(moved, 1) | np.roll(moved, -1))
        if np.max(np.abs(curvature_closed(path)[joined])) > self.curvature_limit:
            return '곡률 초과', None
        wall = np.min(self.grid.clearance(segment_points(path, joined)))
        if wall < self.wall_margin:
            return '벽 여유 부족', None
        # 벽보다 멀고 필수 여유도 넘는 점은 최소 여유나 합격 여부에 영향을 주지 않는다.
        limit = max(wall, self.clearance)
        obstacle = np.min(obstacles.query(segment_points(path, region), distance_upper_bound=limit)[0])
        if obstacle < self.clearance:
            return '장애물 여유 부족', None
        half = self.params.car_half_width
        clearance = min(wall, obstacle) - half
        if self.body is not None:
            # 폐곡선 시작점을 지날 때도 바뀐 점 앞뒤 5칸을 모두 검사한다.
            near = np.flatnonzero(np.convolve(np.pad(moved, 5, mode='wrap'), np.ones(11), 'valid') > 0)
            pts = body_points(path, near, self.body[0], self.body[1], half)
            wall = np.min(self.grid.clearance(pts))
            if wall < self.wall_margin - half:
                return '차체-벽 여유 부족', None
            limit = max(min(clearance, wall), self.clearance - half)
            obstacle = np.min(obstacles.query(pts, distance_upper_bound=limit)[0])
            if obstacle < self.clearance - half:
                return '차체-장애물 여유 부족', None
            clearance = min(clearance, wall, obstacle)
        return '', clearance
