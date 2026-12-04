"""SLSQP detours on a saved course, with the original line outside the detour."""
import copy
import itertools
from concurrent.futures import ThreadPoolExecutor

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components
from scipy.spatial import cKDTree

from lap_planner.corridor import corridor_bounds
from lap_planner.optimizer import optimize_offsets
from lap_planner.reference import normals_closed
from lap_planner.speed import curvature_closed, speed_profile
from lap_planner.tracker import PathTracker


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


def _clusters(points, link, cell=0.05):
    """link 안으로 이어진 점끼리 같은 번호 (0부터). 점을 cell 칸으로 줄인 뒤 C 구현(connected_components)으로 묶는다.
    점 쌍을 Python으로 돌리면 보이지 않는 깊이 점까지 1000개가 넘을 때 한 번에 수백 ms 동안 GIL을 잡아
    주 루프가 멈췄다 (스캔·위치 추정 0.5 s 넘게 수신 없음으로 STOP)."""
    n = len(points)
    if n == 0:
        return np.zeros(0, int)
    keys, inverse = np.unique(np.floor(points / cell).astype(np.int64), axis=0, return_inverse=True)
    centers = (keys + 0.5) * cell
    pairs = cKDTree(centers).query_pairs(link + cell, output_type='ndarray')
    m = len(centers)
    graph = coo_matrix((np.ones(len(pairs)), (pairs[:, 0], pairs[:, 1])), shape=(m, m)) if len(pairs) else \
        coo_matrix((m, m))
    _, labels = connected_components(graph, directed=False)
    return labels[inverse.ravel()]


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
                  채운다. 호출 측은 감속하며 다가가고, 그동안 여기서 계속 다시 계획한다.
    """

    def __init__(self, base, grid, params, lookahead=3.5, leads=(1.5, 1.2, 1.8, 2.2),
                 accept_lateral=0.20, curvature_ratio=1.0, detour_speed=1.0, detour_l1=0.3,
                 obstacle_margin=0.15, wall_margin=None, cell_pad=0.04, block_margin=None, obstacle_depth=0.0,
                 rejoin_distance=1.8, body=None, cluster_gap=0.5, opt_timeout=0.15, wall_like_tol=0.0):
        """lookahead: 경로 앞 이 거리 안의 미지 물체로 회피를 계획한다 [m].
        leads: 회피 경로가 가장 가까운 물체보다 이만큼 앞에서부터 휘기 시작한다 [m], 차례로 시도한다. 물체보다
        훨씬 앞의 코너까지 회피 구간에 넣으면 조향 한계를 넘어 계획이 실패한다 (track_1202 첫 코너 뒤 박스).
        accept_lateral: 회피 경로를 적용할 때 현재 위치와 그 경로 사이 최대 횡오차 [m].
        curvature_ratio: 회피 경로 곡률 상한 = 이 비율 × 조향 한계 곡률. 0.7로 두면 위 왼쪽 코너 앞 박스는
        어느 위치에서도 회피 경로를 만들지 못했다.
        detour_speed: 회피 구간 최고속도 [m/s].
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
        cluster_gap: 이보다 떨어진 물체 점은 다른 묶음으로 보고 피할 방향을 따로 정한다 (2D 거리) [m].
        wall_like_tol: 지도 벽에서 이 거리 안의 미지의 점은 벽으로 보고 wall_margin을 쓴다 (0 = 끔) [m].
        opt_timeout: 최적화 한 번의 시간 한도 [s]. PC에서 30~35 ms라 0.15 s면 느린 Jetson에서 시간 초과로 실패할 수 있다."""
        self.base = base
        self.grid = grid
        self.params = params
        self.lookahead = min(lookahead, base.L / 3)
        self.leads = tuple(leads)
        self.accept_lateral = accept_lateral
        self.curvature_limit = curvature_ratio * np.tan(params.max_steer) / params.wheelbase
        self.detour_speed = detour_speed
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
        self.wall_like_tol = wall_like_tol
        self.block_limit = params.car_half_width + (base.p.obstacle_margin if block_margin is None else block_margin)
        self.executor = ThreadPoolExecutor(max_workers=1)
        self.future = None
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

    def update(self, now, xy, scan):
        """→ (따라갈 추종기, 상태 'clear' / 'detour' / 'blocked'). scan은 지도 좌표 스캔 점 (N,2)."""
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
        distance, idx = self.tree.query(points) if len(points) else (np.empty(0), np.empty(0, int))
        ahead = (base.s[idx] - station) % base.L
        hit = (distance < self.params.margin) & (ahead < self.lookahead)

        if self.future is not None and self.future.done():
            result = self.future.result()
            self.future = None
            self.retry_after = now + 0.3
            if result is None:
                self.failure_note = f'SQP 실패 ({self.last_failure})'
            else:
                path, speeds, entry, exit_distance = result
                candidate = PathTracker(path, speeds, self.detour_params, base.known_clearance,
                                        base.steering_lookup)
                _, lateral, _ = candidate.project(xy, candidate.nearest(xy))
                if abs(lateral) < self.accept_lateral and self.blocking(candidate, xy, points)[0] is None:
                    # 회피 경로는 현재 위치 근처에서 원래 경로와 같으므로 추종 상태를 그대로 넘긴다.
                    handover(follow, candidate, True)
                    self.detour, self.entry_s, self.exit_distance = candidate, entry, exit_distance
                    return candidate, 'detour'
                self.failure_note = (f'SQP 경로 버림: 현재 위치 횡오차 {lateral:+.2f} m' if abs(lateral) >= self.accept_lateral
                                     else 'SQP 경로 버림: 새 스캔에서 회피 경로도 막힘')

        if self.detour is not None:
            block, near = self.blocking(self.detour, xy, points)
            if block is None:
                return self.detour, 'detour'
            hit = hit | near                 # 회피 경로를 막은 점도 다시 계획에 넣는다
        elif np.count_nonzero(hit) < base.p.obstacle_min_points:
            return base, 'clear'
        else:
            block = float(np.min(ahead[hit]))
        self.block_distance = block
        self.obstacle_end_s = float((station + np.max(ahead[hit])) % base.L) if np.any(hit) else None
        if self.future is None and now >= self.retry_after and np.any(hit):
            # Include the sides of the object and the surrounding returns in
            # validation, even when only part of the object intersects the line.
            self.future = self.executor.submit(self.plan, station, points, idx, ahead, hit)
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

    def _add_hidden_depth(self, station, points, indices, ahead, hit, wall):
        """경로 가까이(0.65 m 안) 보이는 물체 점을 경로 진행 방향으로 obstacle_depth까지 복사해 보이지 않는 뒷부분을
        만든다. 경로 방향 오프셋만 늘리면 코너에서는 법선이 모여 실제 거리가 더 가까워지므로(D 박스 뒤 모서리에
        0.15 m), 점으로 넣어 오프셋 경계와 실제 거리 검증 모두에 들어가게 한다."""
        base = self.base
        near = (ahead < self.lookahead) & (np.linalg.norm(points - base.P[indices], axis=1) < 0.65) & ~wall
        if not np.any(near):
            return points, indices, ahead, hit, wall
        tangent = np.column_stack((self.normals[indices[near], 1], -self.normals[indices[near], 0]))
        shifts = np.arange(0.05, self.obstacle_depth + 1e-9, 0.05)
        hidden = (points[near][:, None, :] + shifts[None, :, None] * tangent[:, None, :]).reshape(-1, 2)
        _, hidden_idx = self.tree.query(hidden)
        points = np.vstack((points, hidden))
        indices = np.concatenate((indices, hidden_idx))
        ahead = np.concatenate((ahead, (base.s[hidden_idx] - station) % base.L))
        hit = np.concatenate((hit, np.repeat(hit[near], len(shifts))))
        return points, indices, ahead, hit, np.concatenate((wall, np.zeros(len(hidden), bool)))

    def plan(self, station, points, indices, ahead, hit):
        """회피 경로 → (경로, 속도, 진입 위치, 회피 구간 길이) 또는 None.
        회피를 시작할 위치(가장 가까운 물체 앞 lead)를 self.leads 순서로 바꿔 가며, 처음 성공한 lead에서
        곡률 비용이 가장 작은 경로를 고른다. 물체는 진행 방향 간격(cluster_gap)으로 묶고, 묶음마다 왼쪽·오른쪽을
        따로 정한 조합을 모두 시도한다 (지그재그로 놓인 박스: 실차 1204_1756에서 모두 같은 쪽으로만 피하려다 실패). 앞에 코너가 있으면 짧은 lead, 통로가 좁으면 긴 lead가
        필요해 한 값으로는 track_1202의 두 박스를 모두 통과하지 못했다 (B': 1.2~1.8 m, 위 왼쪽: ≥1.8 m)."""
        base = self.base
        # 지도 벽 가까이(wall_like_tol 안) 보이는 미지의 점은 움직였거나 위치 추정이 어긋난 벽으로 보고 벽 여유를 쓴다.
        # 박스 여유를 쓰면 실차(1204_184328)에서 지도보다 0.15 m 안쪽에 보인 덕트 벽과 박스 사이(0.57 m)를 못 지나갔다.
        known = base.known_clearance or self.grid.clearance
        wall = known(points) < self.wall_like_tol if len(points) else np.zeros(0, bool)
        if self.obstacle_depth > 0:
            points, indices, ahead, hit, wall = self._add_hidden_depth(station, points, indices, ahead, hit, wall)
        distance = (base.s - station) % base.L
        end = min(float(ahead[hit].max()) + self.obstacle_depth + self.rejoin_distance, base.L * 0.45)
        # Project observed spans to lateral bounds of the Frenet corridor.
        planning_clearance = self.clearance + self.cell_pad   # 스캔 점이 한 칸씩 흔들려도 검증을 통과하게
        point_clearance = np.where(wall, self.wall_margin + self.cell_pad, planning_clearance)
        nearby = (ahead >= max(0., ahead[hit].min() - 0.35)) & (ahead <= ahead[hit].max() + 0.35)
        nearby &= np.linalg.norm(points - base.P[indices], axis=1) < 0.65
        obs_idx = indices[nearby]
        obs_d = np.sum((points[nearby] - base.P[obs_idx]) * self.normals[obs_idx], axis=1)
        obs_c = point_clearance[nearby]
        # 박스 점: 앞뒤 '여유 + 0.13'까지 같은 좌우 여유 (직사각형). 보이지 않는 모서리가 있어 이 여분이 안전 여유가 된다
        #   (원으로 줄이면 박스 뒤 모서리에 0.17 m까지 붙어 회피 경로를 버리고 멈췄다).
        # 벽 점: 다 보이므로 앞뒤 Δs에서 √(여유² − Δs²) (원). 직사각형이면 박스 바로 뒤에서 휘어 들어온 벽(1204_184328)이
        #   실제보다 넓게 막는다. 0.05 m는 경로 점 간격·스캔 흔들림 여유.
        gap = np.abs(distance[:, None] - ahead[nearby])
        along = np.maximum(gap - 0.05, 0.)
        is_wall = wall[nearby][None, :]
        covered = np.where(is_wall, along < obs_c, gap <= obs_c + 0.13)
        reach = np.where(is_wall, np.sqrt(np.maximum(obs_c ** 2 - along ** 2, 0.)), obs_c)
        # cluster_gap 안으로 이어진 점끼리 한 묶음 (2D). 진행 방향 거리만으로 묶으면 같은 높이의 박스와 벽이 한 묶음이
        # 되어 '같은 쪽으로 피하라'는 불가능한 조건이 됐다. 묶음은 가까운 순으로 최대 4개, 그 뒤는 마지막 묶음에 합친다.
        labels = _clusters(points[nearby], self.cluster_gap)
        if len(labels):
            first = np.array([ahead[nearby][labels == c].min() for c in range(labels.max() + 1)])
            rank = np.empty(len(first), int)
            rank[np.argsort(first)] = np.arange(len(first))
            labels = np.minimum(rank[labels], 3)
        groups = []
        for c in range(labels.max() + 1 if len(labels) else 0):
            cov = covered & (labels == c)[None, :]
            groups.append((np.max(np.where(cov, obs_d + reach, -np.inf), axis=1),
                           np.min(np.where(cov, obs_d - reach, np.inf), axis=1)))
        obstacles = cKDTree(points[~wall]) if np.any(~wall) else None
        walls = cKDTree(points[wall]) if np.any(wall) else None

        def too_close(pts, box_limit, wall_limit):
            return ((obstacles is not None and np.min(obstacles.query(pts)[0]) < box_limit)
                    or (walls is not None and np.min(walls.query(pts)[0]) < wall_limit))
        # Include two unchanged neighbours on either side for the second
        # differences at the joins, without building a whole-lap Hessian.
        span = (distance <= end + 2 * base.ds_mean) | (distance >= base.L - 2 * base.ds_mean)
        window = np.flatnonzero(span)
        window = window[np.argsort((distance[window] + base.L / 2) % base.L)]
        region = np.flatnonzero((distance <= end + base.ds_mean) | (distance >= base.L - base.ds_mean))
        tried = set()
        fails = {}

        def fail(why):
            fails[why] = fails.get(why, 0) + 1
        for lead in self.leads:
            start = max(0.23, float(ahead[hit].min()) - lead)
            if round(start, 2) in tried:
                continue
            tried.add(round(start, 2))
            movable = (distance >= start) & (distance <= end - 0.23)
            corridor_min = np.where(movable, self.corridor['lo'], 0.)
            corridor_max = np.where(movable, self.corridor['hi'], 0.)
            candidates = []
            for sides in itertools.product((1, -1), repeat=len(groups)):
                lo, hi = corridor_min.copy(), corridor_max.copy()
                for side, (need_lo, need_hi) in zip(sides, groups):
                    if side == 1:
                        lo = np.maximum(lo, need_lo)
                    else:
                        hi = np.minimum(hi, need_hi)
                if np.any(lo > hi):
                    fail('통로 폭 부족')
                    continue
                local, info = optimize_offsets(base.P[window], self.normals[window], lo[window], hi[window],
                                               w_dev=0.0001, maxiter=140, timeout=self.opt_timeout)
                offsets = np.zeros(len(base.P))
                offsets[window] = local
                if not info['success']:
                    fail('최적화 시간 초과' if info['message'].startswith('시간 초과') else '최적화 실패')
                    continue
                path = base.P + offsets[:, None] * self.normals
                moved = np.abs(offsets) > 1e-6
                if not np.any(moved):
                    continue
                # 조향 한계와 벽 여유는 바뀐 점과 원래 경로와의 이음매(양옆 한 점)만 본다. 바뀌지 않은 원래 경로는
                # 경로 생성 때 이미 검증했고, 좁은 곳에서는 margin보다 가깝게 허용되어 있어(track_1202 첫 코너
                # 0.232 m) 함께 보면 그 앞의 물체는 어떤 회피 경로로도 통과하지 못한다.
                joined = np.flatnonzero(moved | np.roll(moved, 1) | np.roll(moved, -1))
                kappa = curvature_closed(path)
                if np.max(np.abs(kappa[joined])) > self.curvature_limit:
                    fail('곡률 초과')
                    continue
                if np.min(self.grid.clearance(segment_points(path, joined))) < self.wall_margin:
                    fail('벽 여유 부족')
                    continue
                if too_close(segment_points(path, region), self.clearance, self.wall_margin):
                    fail('장애물 여유 부족')
                    continue
                if self.body is not None:
                    near = np.flatnonzero(np.convolve(moved, np.ones(11), 'same') > 0)    # 바뀐 점 ±5칸
                    pts = body_points(path, near, self.body[0], self.body[1], self.params.car_half_width)
                    half = self.params.car_half_width
                    if np.min(self.grid.clearance(pts)) < self.wall_margin - half:
                        fail('차체-벽 여유 부족')
                        continue
                    if too_close(pts, self.clearance - half, self.wall_margin - half):
                        fail('차체-장애물 여유 부족')
                        continue
                ds = np.linalg.norm(np.roll(path, -1, axis=0) - path, axis=1)
                in_detour = (distance <= end) | (distance >= base.L - base.ds_mean)
                limits = np.where(in_detour, np.minimum(base.v, self.detour_speed), base.v)
                speeds, _ = speed_profile(path, ds, float(base.v.max()), self.params.a_lat,
                                          self.params.a_acc, self.params.a_dec, 0., limits=limits)
                candidates.append((info['J'], path, speeds))
            if candidates:
                _, path, speeds = min(candidates, key=lambda candidate: candidate[0])
                self.last_failure = ''
                return path, speeds, station, end
        self.last_failure = ', '.join(f'{k} {v}' for k, v in fails.items()) or '시도 없음'
        return None
