"""premapped 주행 상태 기계 (ROS 의존성 없음).

저장 코스 주행은 MAP 제어기 하나로 달리고, 장애물은 SQP 회피 경로로 피한다. 회피 경로를 못 만들 때만
단계적으로 넘어간다.

  MAP        원래 경로나 SQP 회피 경로를 추종
  APPROACH   경로 앞이 막혔는데 회피 경로가 아직 없음 → MAP 목표 속도로 접근하며 SQP를 계속 시도
             (hold_distance 이내 또는 정면 안전 정지 시 정지). 회피 경로가 생기면 MAP
  DISPARITY  APPROACH에서 차가 멈췄는데도 회피 경로가 없거나, MAP 중에 stuck_time 넘게 멈춰 있음(정면 안전 정지
             등으로 경로를 진행할 수 없음) → 반응형(Disparity)에 넘긴다.
             통과 가능 판단·후진은 mode_manager가 한다. 장애물 끝을 지나 원래 경로로 돌아오거나,
             멈춘·후진 중에 SQP 경로가 생기면 MAP
  STOP       위치 추정·오도메트리 또는 스캔을 쓸 수 없음 → 정지 (원인이 풀리면 직전 상태로)

mode_manager에는 상태를 요청으로 보낸다: MAP → 'map', APPROACH → 'approach', DISPARITY → 'disparity', STOP → 'stop'.
"""
import math

from lap_planner.tracker import wrap_angle

MAP, APPROACH, DISPARITY, STOP = 'MAP', 'APPROACH', 'DISPARITY', 'STOP'
REQUEST = {MAP: 'map', APPROACH: 'approach', DISPARITY: 'disparity', STOP: 'stop'}


def pose_in_map(odom_pose, map_from_odom):
    x, y, yaw = odom_pose
    dx, dy, angle = map_from_odom
    c, s = math.cos(angle), math.sin(angle)
    return dx + c * x - s * y, dy + s * x + c * y, wrap_angle(angle + yaw)


class OdomFallback:
    """마지막 지도 보정으로 주행할 수 있는 시간·누적 거리와 재정합을 관리한다."""

    def __init__(self, max_time, max_distance, recovery_shift, recovery_heading):
        self.max_time = max_time
        self.max_distance = max_distance
        self.recovery_shift = recovery_shift
        self.recovery_heading = recovery_heading
        self.reset()

    def reset(self):
        self.correction = None
        self.matched_at = None
        self.last_odom = None
        self.distance = 0.0
        self.lost = False
        self.stop_required = False
        self.large_recovery = False

    def step(self, now, odom, correction, matched_at, can_continue, stopped):
        """→ (사용할 map→odom 보정, 오도메트리로 주행 중인지, 정지 이유)."""
        if odom is None:
            self.lost = self.stop_required = True
            return None, False, '오도메트리 수신 없음 또는 오래됨'

        if self.last_odom is not None:
            self.distance += math.hypot(odom[0] - self.last_odom[0], odom[1] - self.last_odom[1])
        self.last_odom = odom
        if correction is not None:
            if self.lost and self.correction is not None:
                x, y, yaw = pose_in_map(odom, self.correction)
                nx, ny, nyaw = pose_in_map(odom, correction)
                self.large_recovery |= (math.hypot(nx - x, ny - y) > self.recovery_shift
                                        or abs(wrap_angle(nyaw - yaw)) > self.recovery_heading)
                if self.large_recovery and not stopped:
                    self.stop_required = True
                    return None, False, '재정합 보정량 큼 → 정지 후 적용'
            if self.lost or self.matched_at != matched_at:
                self.distance = 0.0
            self.correction, self.matched_at = correction, matched_at
            self.lost = self.stop_required = self.large_recovery = False
            return correction, False, ''

        self.lost = True
        if self.correction is None:
            return None, False, '지도 정합 대기'
        if self.stop_required or not can_continue:
            self.stop_required = True
            return None, False, '지도 재정합 대기'
        elapsed = now - self.matched_at
        if (elapsed < 0.0 or (self.max_time != 0 and elapsed >= self.max_time)
                or (self.max_distance != 0 and self.distance >= self.max_distance)):
            self.stop_required = True
            return None, False, f'오도메트리 주행 한도 도달 ({elapsed:.2f} s, {self.distance:.2f} m)'
        return self.correction, True, ''


class SupervisorParams:
    def __init__(self, **kw):
        self.near_distance = 0.8        # 막힌 곳이 이보다 가까울 때 멈추면 정면 안전 정지로 보고 handoff_time 뒤 넘긴다 [m]
        self.hold_distance = 0.0        # >0이면 회피 경로 없이 막힌 곳이 이보다 가까워지면 멈춘다 [m]. 더 다가가면 SQP가
                                        # 꺾을 거리가 없어(약 1.2 m 필요) 실패만 하다 충돌 직전까지 붙고 오래 후진했다 (1204_1756)
        self.handoff_speed = 0.05       # 이보다 느리면 멈춘 것으로 본다 [m/s]
        self.handoff_time = 0.5         # APPROACH에서 이만큼 멈춰 있으면 DISPARITY [s]
        self.stuck_time = 1.0           # MAP 중 이만큼 멈춰 있으면 DISPARITY [s] (조이스틱 정지는 제외)
        self.rejoin_margin = 0.5        # 장애물 끝보다 이만큼 지나야 MAP 복귀 [m]
        self.rejoin_lateral = 0.20      # 복귀할 때 원래 경로와의 최대 횡오차 [m]
        self.rejoin_heading_deg = 20.0  # 복귀할 때 경로와의 최대 방향 차이 [deg]
        self.sqp_resume_speed = 0.10    # DISPARITY 중 SQP 경로가 생겼을 때 속도가 이 이하(정지·후진)면 MAP 복귀 [m/s]
        for k, v in kw.items():
            if not hasattr(self, k):
                raise ValueError(f'모르는 파라미터: {k}')
            setattr(self, k, v)


class PremappedSupervisor:
    def __init__(self, params=None):
        self.p = params or SupervisorParams()
        self.state = STOP
        self.resume = MAP               # STOP이 풀리면 돌아갈 상태
        self.stopped_since = None
        self.end_s = None               # DISPARITY로 넘길 때 장애물 끝 (원래 경로 진행 거리)
        self.reason = '시작: 위치 추정 대기'

    def step(self, now, ready, status, block_distance, obstacle_end_s, speed, station, lateral,
             heading_error, lap_length, not_ready_reason='', can_move=True, stuck_end_s=None,
             allow_disparity=True, early_gap=False, failed_obstacle_end_s=None):
        """→ (상태, 속도 상한 [m/s], 상태가 바뀌었으면 이유 문자열 아니면 None).
        ready: 위치 추정·스캔이 유효한지. status: LocalAvoidance 상태 ('clear' / 'detour' / 'blocked').
        speed: 실측 속도. station/lateral/heading_error: 원래 경로 기준 진행 거리, 횡오차, 방향 차이 [rad].
        can_move: 조이스틱이 주행을 허용하는지 (아니면 멈춰 있어도 정지 판정을 하지 않는다).
        allow_disparity: 지도 정합이 유효할 때 장애물 통과·후진을 Disparity에 맡길 수 있다.
        stuck_end_s: MAP 중 멈춰서 넘길 때 복귀 기준이 될 원래 경로 진행 거리 (회피 경로 끝 등)."""
        p = self.p
        before = self.state
        if not ready:
            if self.state != STOP:
                self.resume = self.state
            self.stopped_since = None
            return self._set(STOP, not_ready_reason or '위치 추정 무효', before)
        if self.state == STOP:
            self.state = self.resume
            self.reason = '위치 추정 회복'

        if self.state == DISPARITY:
            if obstacle_end_s is not None and self.end_s is not None and \
                    self._progress(obstacle_end_s, self.end_s, lap_length) > 0:
                self.end_s = obstacle_end_s            # 더 먼 곳까지 막혀 있으면 넘어설 지점을 늘린다
            passed = self.end_s is None or \
                self._progress(station, self.end_s, lap_length) >= p.rejoin_margin
            if status == 'detour' and speed <= p.sqp_resume_speed:       # 멈췄거나 후진 중 (후진은 음수)
                return self._set(MAP, '멈춘 상태에서 SQP 회피 경로 생성 → MAP', before, inf=True)
            if passed and abs(lateral) < p.rejoin_lateral and \
                    abs(math.degrees(heading_error)) < p.rejoin_heading_deg:
                return self._set(MAP, f'장애물을 지나 경로 복귀 (횡오차 {lateral:+.2f} m) → MAP', before, inf=True)
            return DISPARITY, 0.0, None

        # A completed, rejected plan still refers to its original obstacle even
        # when the current scan briefly labels the centerline clear.
        if (allow_disparity and can_move and status != 'detour' and failed_obstacle_end_s is not None
                and self._progress(station, failed_obstacle_end_s, lap_length) < p.rejoin_margin):
            self.stopped_since = None
            self.end_s = failed_obstacle_end_s
            return self._set(DISPARITY, 'SQP 회피 경로 생성 실패 → Disparity', before)

        if abs(speed) < p.handoff_speed and can_move and allow_disparity:
            self.stopped_since = now if self.stopped_since is None else self.stopped_since
        else:
            self.stopped_since = None
        if status != 'blocked':
            if self.state != MAP:
                self.stopped_since = None
            elif self.stopped_since is not None and now - self.stopped_since >= p.stuck_time:
                self.stopped_since = None
                self.end_s = stuck_end_s
                return self._set(DISPARITY, f'MAP 경로로 {p.stuck_time:.1f} s 넘게 진행 못 함 (정면 안전 정지 등) '
                                 '→ Disparity', before)
            return self._set(MAP, 'SQP 회피 경로 적용' if status == 'detour' else '경로 앞 비어 있음',
                             before, inf=True)
        if (early_gap and self.state == APPROACH and can_move and allow_disparity
                and speed > p.handoff_speed and obstacle_end_s is not None):
            self.end_s = obstacle_end_s
            self.stopped_since = None
            return self._set(DISPARITY, f'{block_distance:.2f} m 앞 덕트 장애물, 연속 스캔 통과 가능 → Disparity', before)
        cap = 0.0 if block_distance is not None and block_distance <= p.hold_distance else math.inf
        # 막힌 곳 바로 앞에서 멈췄으면(정면 안전 정지) handoff_time, 그 전에 멈췄으면(출발 직후 가속 전 등) stuck_time
        at_stop = block_distance is not None and block_distance <= p.near_distance
        wait = p.handoff_time if at_stop else p.stuck_time
        if self.state == APPROACH and self.stopped_since is not None and now - self.stopped_since >= wait:
            self.stopped_since = None
            self.end_s = obstacle_end_s
            where = f'{block_distance:.2f} m 앞' if block_distance is not None else '앞'
            return self._set(DISPARITY, f'{where} 장애물 앞에서 정지했는데 회피 경로 없음 → Disparity', before)
        if self.state != APPROACH:
            where = f'{block_distance:.2f} m 앞' if block_distance is not None else '앞'
            self.state, self.reason = APPROACH, f'{where} 장애물, 회피 경로 없음 → SQP 재시도'
            return APPROACH, cap, self.reason
        return APPROACH, cap, None

    @staticmethod
    def _progress(s, ref, lap_length):
        """s가 ref보다 앞이면 +, 뒤면 − (한 바퀴의 절반 안에서)."""
        return (s - ref + lap_length / 2) % lap_length - lap_length / 2

    def _set(self, state, reason, before, inf=False):
        self.state = state
        cap = math.inf if inf else 0.0
        if state == before:
            return state, cap, None
        self.reason = reason
        if state != DISPARITY:
            self.end_s = None if state == MAP else self.end_s
        return state, cap, reason
