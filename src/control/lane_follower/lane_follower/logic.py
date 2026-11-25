"""lane_follower 판단 로직 (ROS 의존성 없음).
차선 중심선(차 기준 x 앞, y 왼쪽 점들) → Pure Pursuit 조향 + 코너 감속.
시뮬레이터 검증본(race_controller.py v1.5)의 카메라 모드와 같은 계산."""
import collections
import math


class Params:
    def __init__(self, **kw):
        self.v_max = 3.0            # 최고속도 [m/s]
        self.v_min = 1.0
        self.a_lat = 4.0            # 코너 횡가속도 한계 [m/s^2]
        self.q_l1 = 0.5             # L1 = q_l1 + m_l1 * 속도
        self.m_l1 = 0.3
        self.l1_min = 0.5
        self.l1_max = 2.0
        self.wheelbase = 0.33
        self.max_steer = 0.4
        self.distances = [0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0]   # 중심선에서 뽑을 점 거리 [m]
        self.max_dist = 3.0         # 이보다 먼 점은 엉뚱한 점으로 버림 [m]
        self.jump = 0.5             # 직전보다 옆으로 이만큼 튀면 잠깐(0.3초) 버림 [m]
        self.hold = 0.5             # 차선을 놓쳐도 이 시간 동안 조향 유지 + 감속 [s]
        self.min_path = 1.0         # 보이는 중심선이 이보다 짧으면(테이프 끝 등) '놓침'으로 처리 [m]
        self.predict_t = 0.1        # 지연 보상 [s], 0이면 끔
        self.rate_hz = 40.0
        for k, v in kw.items():
            if not hasattr(self, k):
                raise ValueError(f'모르는 파라미터: {k}')
            setattr(self, k, v)


def sample_path(path_xy, distances):
    """중심선 점 목록(가까운 순) → 차에서 직선거리 d가 되는 첫 점들."""
    out, k = [], 0
    for d in distances:
        while k < len(path_xy) and math.hypot(*path_xy[k]) < d:
            k += 1
        if k >= len(path_xy):
            break
        out.append(path_xy[k])
    return out


def to_future_frame(points, dx, dy, dyaw):
    c, s = math.cos(dyaw), math.sin(dyaw)
    return [(c * (x - dx) + s * (y - dy), -s * (x - dx) + c * (y - dy)) for x, y in points]


def integrate(cmds, dt, wheelbase):
    x = y = yaw = 0.0
    for v, s in cmds:
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw += v / wheelbase * math.tan(s) * dt
    return x, y, yaw


def pure_pursuit(points, speed_now, p):
    """점들 → (목표속도, 조향). 가장 먼 점의 휘어짐으로 코너 감속, L1에 가까운 점으로 조향."""
    fx, fy = points[-1]
    k_far = abs(2.0 * fy / (fx * fx + fy * fy))
    v = p.v_max if k_far < 1e-6 else min(p.v_max, math.sqrt(p.a_lat / k_far))
    v = max(p.v_min, v)
    l1 = max(p.l1_min, min(p.l1_max, p.q_l1 + p.m_l1 * speed_now))
    x, y = min(points, key=lambda q: abs(math.hypot(q[0], q[1]) - l1))
    if x <= 0.0:
        return 0.0, 0.0
    return v, math.atan(p.wheelbase * 2.0 * y / (x * x + y * y))


class LaneLogic:
    def __init__(self, params=None):
        self.p = params or Params()
        self.history = collections.deque()      # (시각, 속도, 조향) : /drive로 실제 보낸 명령
        self.speed_now = 0.0
        self.steer_now = 0.0
        self.ok_t = -1e9
        self.last_y, self.last_y_t = None, -1e9
        self.rejects = 0
        self.hold_s = 0.0
        self.steer_good = 0.0                   # 마지막으로 정상 차선에서 계산한 조향

    def on_drive(self, now, speed, steer):
        self.speed_now, self.steer_now = speed, steer
        self.history.append((now, speed, steer))

    def check(self, now, points):
        """엉뚱한 점이면 None."""
        if not points:
            return None
        pts = [q for q in points if q[0] > 0.05 and math.hypot(q[0], q[1]) <= self.p.max_dist]
        if not pts:
            self.rejects += 1
            return None
        my = sum(q[1] for q in pts) / len(pts)
        if self.last_y is not None and now - self.last_y_t < 0.3 and abs(my - self.last_y) > self.p.jump:
            self.rejects += 1
            return None
        self.last_y, self.last_y_t = my, now
        return pts

    def step(self, now, points):
        """points: 차 기준 중심선 점들(최신, 끊겼으면 None) → (속도, 조향, 차선 정상 여부)."""
        pts = self.check(now, points)
        if pts and self.p.predict_t > 0:
            while self.history and self.history[0][0] < now - self.p.predict_t:
                self.history.popleft()
            fut = integrate([(v, s) for _, v, s in self.history], 1.0 / self.p.rate_hz, self.p.wheelbase)
            # 차 바로 앞(0.3 m 안) 점은 잡음이 조향을 크게 흔들어서 뺌
            pts = [q for q in to_future_frame(pts, *fut) if q[0] > 0.05 and math.hypot(*q) > 0.3]
        if pts and math.hypot(*pts[-1]) < self.p.min_path:
            pts = None                          # 테이프가 끝나 가서 짧은 중심선 → 믿지 않음
        if pts:
            self.ok_t = now
            v, s = pure_pursuit(pts, self.speed_now, self.p)
            self.steer_good = max(-self.p.max_steer, min(self.p.max_steer, s))
            return v, self.steer_good, True
        if now - self.ok_t < self.p.hold:
            self.hold_s += 1.0 / self.p.rate_hz
            return min(self.speed_now, self.p.v_min), self.steer_good, False   # 잠깐 놓침 → 마지막 정상 조향 유지, 감속
        return 0.0, self.steer_good, False
