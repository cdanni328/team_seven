"""premapped 주행 상태 기계 (ROS 의존성 없음).

저장 코스 주행은 MAP 제어기 하나로 달리고, 장애물은 SQP 회피 경로로 피한다. 회피 경로를 못 만들 때만
단계적으로 넘어간다.

  MAP        원래 경로나 SQP 회피 경로를 추종
  APPROACH   경로 앞이 막혔는데 회피 경로가 아직 없음 → MAP으로 감속하며 다가가고, 그동안 SQP를 계속 시도
             (막힌 곳 stop_distance 앞까지 approach_min_speed로 줄이고, 그 뒤에도 그 속도로 기어간다. 멈추는 것은
             충돌 직전의 정면 안전 정지뿐). 회피 경로가 생기면 MAP
  DISPARITY  APPROACH에서 차가 멈췄는데도 회피 경로가 없거나, MAP 중에 stuck_time 넘게 멈춰 있음(정면 안전 정지
             등으로 경로를 진행할 수 없음) → 반응형(Disparity)에 넘긴다.
             통과 가능 판단·후진은 mode_manager가 한다. 장애물 끝을 지나 원래 경로로 돌아오거나,
             멈춘·후진 중에 SQP 경로가 생기면 MAP
  STOP       위치 추정 무효 또는 스캔 없음 → 정지 (원인이 풀리면 직전 상태로)

mode_manager에는 상태를 요청으로 보낸다: MAP → 'map', APPROACH → 'approach', DISPARITY → 'disparity', STOP → 'stop'.
"""
import math

MAP, APPROACH, DISPARITY, STOP = 'MAP', 'APPROACH', 'DISPARITY', 'STOP'
REQUEST = {MAP: 'map', APPROACH: 'approach', DISPARITY: 'disparity', STOP: 'stop'}


class SupervisorParams:
    def __init__(self, **kw):
        self.stop_distance = 1.2        # 막힌 곳보다 이만큼 앞(차 기준점)까지 approach_min_speed로 줄인다 [m]
        self.near_distance = 0.8        # 막힌 곳이 이보다 가까울 때 멈추면 정면 안전 정지로 보고 handoff_time 뒤 넘긴다 [m]
        self.hold_distance = 0.0        # >0이면 회피 경로 없이 막힌 곳이 이보다 가까워지면 멈춘다 [m]. 더 다가가면 SQP가
                                        # 꺾을 거리가 없어(약 1.2 m 필요) 실패만 하다 충돌 직전까지 붙고 오래 후진했다 (1204_1756)
        self.approach_decel = 1.0       # 다가갈 때 감속 [m/s^2]
        self.approach_min_speed = 0.35  # 멈출 곳 전까지 최소 속도 [m/s]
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

    def approach_speed(self, block_distance):
        """막힌 곳까지 거리 → stop_distance 앞에서 approach_min_speed가 되는 속도 상한. 그 안에서도 0으로 하지 않고
        approach_min_speed로 기어가며 SQP를 시도한다 (멈추는 것은 mode_manager의 정면 안전 정지)."""
        if block_distance is None:
            return self.p.approach_min_speed
        if block_distance <= self.p.hold_distance:
            return 0.0
        room = block_distance - self.p.stop_distance
        if room <= 0.0:
            return self.p.approach_min_speed
        return max(self.p.approach_min_speed, math.sqrt(2.0 * self.p.approach_decel * room))

    def step(self, now, ready, status, block_distance, obstacle_end_s, speed, station, lateral,
             heading_error, lap_length, not_ready_reason='', can_move=True, stuck_end_s=None):
        """→ (상태, 속도 상한 [m/s], 상태가 바뀌었으면 이유 문자열 아니면 None).
        ready: 위치 추정·스캔이 유효한지. status: LocalAvoidance 상태 ('clear' / 'detour' / 'blocked').
        speed: 실측 속도. station/lateral/heading_error: 원래 경로 기준 진행 거리, 횡오차, 방향 차이 [rad].
        can_move: 조이스틱이 주행을 허용하는지 (아니면 멈춰 있어도 정지 판정을 하지 않는다).
        stuck_end_s: MAP 중 멈춰서 넘길 때 복귀 기준이 될 원래 경로 진행 거리 (회피 경로 끝 등)."""
        p = self.p
        before = self.state
        if not ready:
            if self.state != STOP:
                self.resume = self.state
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

        if abs(speed) < p.handoff_speed and can_move:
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
        cap = self.approach_speed(block_distance)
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
            self.state, self.reason = APPROACH, f'{where} 장애물, 회피 경로 없음 → 감속하며 SQP 재시도'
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
