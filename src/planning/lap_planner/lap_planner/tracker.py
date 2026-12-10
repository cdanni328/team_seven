"""2랩 이후 경로 추종 (L1 목표점과 MAP 조향) + 건강 상태 판정. 구현명세서 7.2 '추종'.

active = false가 되는 조건 (하나라도):
  TF가 오래됨, 횡오차 > max_lateral, 방향 차이 > max_heading_deg, 연속 두 주기 pose 점프 > max_jump,
  경로 위 장애물, 관측 차선 경계 여유 부족, 카메라 구간에서 확인할 차선 경계 없음
다시 active = true: 모든 조건이 reengage_time 연속 정상이고 |횡오차| < reengage_lateral.
처음 REPEAT에 들어갈 때도 같은 재진입 규칙을 쓴다.

장애물 판정은 '지도에 없던 물체' 또는 '위치가 크게 틀림'을 잡는 것이 목적이다. 최적 경로는 벽에서 margin
(car_half_width + safety_margin)까지 붙으므로, 이미 지도에 있는 벽·박스의 점(지도 점유 칸에서 obstacle_known_tol
안)은 세지 않는다. 그러지 않으면 위치추정이 몇 cm만 흔들려도 벽 점이 걸린다(시뮬레이션에서 한 바퀴 2~3회).
위치가 obstacle_known_tol보다 크게 틀리면 스캔 점이 지도의 벽에서 벗어나므로 여전히 걸린다.
"""
import math

import numpy as np


class TrackerParams:
    def __init__(self, **kw):
        self.wheelbase = 0.33
        self.max_steer = 0.4
        self.q_l1 = 0.5
        self.m_l1 = 0.3
        self.l1_min = 0.5
        self.l1_max = 2.0
        self.speed_step = math.inf       # 현재 실측 속도에서 한 번에 요청할 수 있는 증가량 [m/s]
        # 실측 속도 + speed_step만으로는 멈춘 실차가 출발하지 못한다 (0.2 m/s는 정지 마찰을 못 이겨 실측 속도가
        # 계속 0 → 명령도 계속 0.2). 경로 목표 속도가 이보다 크면 최소 이 속도를 요청한다. 가속 한계는 mode_manager.
        self.start_speed = 0.0
        self.predict_t = 0.1
        self.speed_lookahead = 0.5       # 이 거리 앞까지 속도 프로파일 최솟값 [m]
        self.search_window = 40          # 가장 가까운 점은 직전 인덱스 ±이 범위에서만
        self.car_half_width = 0.15
        self.lane_margin = 0.25
        self.tf_max_age = 0.2
        self.max_lateral = 0.30
        self.max_heading_deg = 35.0
        self.max_jump = 0.30
        self.obstacle_s0 = 0.3
        self.obstacle_s1 = 2.0
        self.obstacle_margin = 0.05
        self.obstacle_min_points = 3
        self.obstacle_known_tol = 0.10      # 지도 점유 칸에서 이 거리 안의 점은 이미 아는 벽·박스 [m]
        self.reengage_time = 1.0
        self.reengage_lateral = 0.15
        for k, v in kw.items():
            if not hasattr(self, k):
                raise ValueError(f'모르는 파라미터: {k}')
            setattr(self, k, v)


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def predict_pose(x, y, yaw, v, steer, t, wheelbase, steps=5):
    """자전거 모델로 t초 뒤 pose."""
    if t <= 0.0 or abs(v) < 1e-6:
        return x, y, yaw
    dt = t / steps
    for _ in range(steps):
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v / wheelbase * math.tan(steer) * dt
    return x, y, yaw


def lane_check(edges, required, speed, steer, command_speed, command_steer, p):
    """차 기준 차선 경계와 지연 보상한 전·후륜 궤적의 횡간격을 비교한다."""
    if not edges:
        return '차선 경계 미확인' if required else ''

    x0, y0, yaw = predict_pose(0.0, 0.0, 0.0, speed, steer, p.predict_t, p.wheelbase)
    horizon = max(0.8, 0.8 * max(abs(speed), command_speed))
    distance = np.linspace(0.0, horizon, 13)
    curvature = math.tan(command_steer) / p.wheelbase
    turn = curvature * distance
    # 직선(curvature=0)에서도 유효한 원호 좌표. 앞바퀴 쪽 궤적도 같은 경계와 비교한다.
    arc_x = distance * np.sinc(turn / np.pi)
    arc_y = distance * np.sin(turn / 2.0) * np.sinc(turn / (2.0 * np.pi))
    c, s = math.cos(yaw), math.sin(yaw)
    rear_x = x0 + c * arc_x - s * arc_y
    rear_y = y0 + s * arc_x + c * arc_y
    xs = np.concatenate((rear_x, rear_x + p.wheelbase * np.cos(yaw + turn)))
    ys = np.concatenate((rear_y, rear_y + p.wheelbase * np.sin(yaw + turn)))
    return check_lane_clearance(edges, required, xs, ys, p.lane_margin)


def check_lane_clearance(edges, required, xs, ys, margin):
    checked = False
    for side, points in edges:
        edge_y = np.interp(xs, points[:, 0], points[:, 1], left=np.nan, right=np.nan)
        clearance = side * (edge_y - ys)
        valid = np.isfinite(clearance)
        if valid.any():
            checked = True
            if np.min(clearance[valid]) < margin:
                return '카메라 차선 경계 여유 부족'
    return '차선 경계 미확인' if required and not checked else ''


class PathTracker:
    def __init__(self, path, speeds, params=None, known_clearance=None, steering_lookup=None):
        """known_clearance: 점들 (M,2) → 지도 장애물까지 거리 (M,) (경로를 만든 지도의 GridMap.clearance). 없으면 거르지 않음."""
        self.p = params or TrackerParams()
        self.known_clearance = known_clearance
        self.steering_lookup = steering_lookup
        self.P = np.asarray(path, dtype=float)
        self.v = np.asarray(speeds, dtype=float)
        self.N = len(self.P)
        nxt = np.roll(self.P, -1, axis=0)
        seg = nxt - self.P
        self.seg_len = np.hypot(seg[:, 0], seg[:, 1])
        self.seg_len[self.seg_len < 1e-9] = 1e-9
        self.s = np.concatenate([[0.0], np.cumsum(self.seg_len)[:-1]])
        self.L = float(np.sum(self.seg_len))
        self.yaw = np.arctan2(seg[:, 1], seg[:, 0])
        self.ds_mean = self.L / self.N
        self.idx = None
        self.active = False
        self.healthy_since = None
        self.last_xy = None
        self.reason = 'REPEAT 시작 (재진입 조건 확인 중)'

    # ---------------------------------------------------------------- 기하
    def nearest(self, xy):
        if self.idx is None:
            cand = np.arange(self.N)
        else:
            w = self.p.search_window
            cand = (self.idx + np.arange(-w, w + 1)) % self.N
        d2 = np.sum((self.P[cand] - np.asarray(xy)) ** 2, axis=1)
        return int(cand[np.argmin(d2)])

    def project(self, xy, i):
        """점을 i 앞뒤 구간에 투영 → (호 길이 s, 부호 있는 횡오차(+ 왼쪽), 구간 방향)."""
        best = None
        for j in ((i - 1) % self.N, i):
            a = self.P[j]
            b = self.P[(j + 1) % self.N]
            ab = b - a
            t = float(np.clip(np.dot(np.asarray(xy) - a, ab) / max(np.dot(ab, ab), 1e-12), 0.0, 1.0))
            q = a + t * ab
            d = math.hypot(xy[0] - q[0], xy[1] - q[1])
            if best is None or d < best[0]:
                cross = ab[0] * (xy[1] - a[1]) - ab[1] * (xy[0] - a[0])
                lat = math.copysign(d, cross) if d > 1e-12 else 0.0
                best = (d, (self.s[j] + t * self.seg_len[j]) % self.L, lat, self.yaw[j])
        return best[1], best[2], best[3]

    def point_at(self, s):
        s = s % self.L
        j = int(np.searchsorted(self.s, s, side='right') - 1) % self.N
        t = (s - self.s[j]) / self.seg_len[j]
        return self.P[j] + t * (self.P[(j + 1) % self.N] - self.P[j])

    def speed_ahead(self, i):
        k = max(1, int(math.ceil(self.p.speed_lookahead / self.ds_mean)) + 1)
        return float(np.min(self.v[(i + np.arange(k)) % self.N]))

    def obstacle_points(self, scan_xy, s0):
        """경로 앞 [s0+obstacle_s0, s0+obstacle_s1] 구간에서 경로 가까이 있는 스캔 점 개수."""
        if scan_xy is None or len(scan_xy) == 0:
            return 0
        pts = np.asarray(scan_xy, dtype=float).reshape(-1, 2)
        ss = np.arange(s0 + self.p.obstacle_s0, s0 + self.p.obstacle_s1 + 1e-9, 0.05)
        poly = np.array([self.point_at(s) for s in ss])
        center = poly[len(poly) // 2]
        reach = (self.p.obstacle_s1 - self.p.obstacle_s0) / 2.0 + 0.5
        pts = pts[np.hypot(*(pts - center).T) < reach]
        if len(pts) and self.known_clearance is not None:
            pts = pts[self.known_clearance(pts) > self.p.obstacle_known_tol]
        if len(pts) == 0:
            return 0
        a, b = poly[:-1], poly[1:]
        ab = b - a
        ab2 = np.maximum(np.sum(ab * ab, axis=1), 1e-12)
        ap = pts[:, None, :] - a[None, :, :]
        t = np.clip(np.sum(ap * ab[None], axis=2) / ab2[None], 0.0, 1.0)
        q = a[None] + t[..., None] * ab[None]
        dist = np.min(np.hypot(*(pts[:, None, :] - q).transpose(2, 0, 1)), axis=1)
        return int(np.count_nonzero(dist < self.p.car_half_width + self.p.obstacle_margin))

    # ---------------------------------------------------------------- 한 주기
    def step(self, now, x, y, yaw, v, steer, tf_age, scan_xy=None, lane_edges=(), lane_required=False, check_route_lanes=False):
        """→ (속도, 조향, active, 이유, 상태가 바뀌었는지)."""
        p = self.p
        jump = 0.0 if self.last_xy is None else math.hypot(x - self.last_xy[0], y - self.last_xy[1])
        self.last_xy = (x, y)

        # 건강 상태는 실제 pose, 제어는 지연 보상한 pose
        i = self.nearest((x, y))
        self.idx = i
        s_now, lat, path_yaw = self.project((x, y), i)
        hdg = wrap_angle(yaw - path_yaw)

        xp, yp, yawp = predict_pose(x, y, yaw, v, steer, p.predict_t, p.wheelbase)
        ip = self.nearest((xp, yp))
        s_p, _, _ = self.project((xp, yp), ip)
        l1 = min(max(p.q_l1 + p.m_l1 * abs(v), p.l1_min), p.l1_max)
        tx, ty = self.point_at(s_p + l1)
        dx, dy = tx - xp, ty - yp
        c, s = math.cos(yawp), math.sin(yawp)
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        ld2 = max(lx * lx + ly * ly, 1e-6)
        curvature = 2.0 * ly / ld2
        steer_cmd = self.steering_lookup.angle(v * v * curvature, v) if self.steering_lookup else None
        if steer_cmd is None:
            steer_cmd = math.atan(p.wheelbase * curvature)
        steer_cmd = max(-p.max_steer, min(p.max_steer, steer_cmd))
        speed_cmd = min(self.speed_ahead(ip), max(p.start_speed, max(0.0, v) + p.speed_step))

        reasons = []
        if tf_age > p.tf_max_age:
            reasons.append(f'TF {tf_age:.2f} s 지연')
        if abs(lat) > p.max_lateral:
            reasons.append(f'횡오차 {lat:+.2f} m')
        if abs(math.degrees(hdg)) > p.max_heading_deg:
            reasons.append(f'방향 차이 {math.degrees(hdg):+.0f}°')
        if jump > p.max_jump:
            reasons.append(f'위치 점프 {jump:.2f} m')
        n_obs = self.obstacle_points(scan_xy, s_now)
        if n_obs >= p.obstacle_min_points:
            reasons.append(f'경로 위 장애물 점 {n_obs}개')
        if check_route_lanes and lane_edges:
            # Inspect the route through the bend, using the measured pose for
            # the vehicle's current front axle and the path ahead for the rest.
            horizon = max(0.8, 0.8 * max(abs(v), speed_cmd))
            distances = np.linspace(0.1, horizon, 12)
            samples = np.array([(x, y), (x + p.wheelbase * math.cos(yaw), y + p.wheelbase * math.sin(yaw))]
                               + [self.point_at(s_now + d) for d in distances]
                               + [self.point_at(s_now + d + p.wheelbase) for d in distances])
            dx, dy = (samples - (x, y)).T
            c, s = math.cos(yaw), math.sin(yaw)
            lane_reason = check_lane_clearance(lane_edges, lane_required, c * dx + s * dy,
                                               -s * dx + c * dy, p.lane_margin)
        else:
            lane_reason = lane_check(lane_edges, lane_required, v, steer, speed_cmd, steer_cmd, p)
        if lane_reason:
            reasons.append(lane_reason)

        changed = False
        if self.active:
            if reasons:
                self.active = False
                self.healthy_since = None
                self.reason = ', '.join(reasons)
                changed = True
        else:
            if not reasons and abs(lat) < p.reengage_lateral:
                if self.healthy_since is None:
                    self.healthy_since = now
                elif now - self.healthy_since >= p.reengage_time:
                    self.active = True
                    self.reason = '정상'
                    changed = True
            else:
                self.healthy_since = None
                new_reason = ', '.join(reasons) if reasons else f'횡오차 {lat:+.2f} m (재진입 기준 {p.reengage_lateral} m)'
                self.reason = new_reason
        return speed_cmd, steer_cmd, self.active, self.reason, changed
