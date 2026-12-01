"""mode_manager 판단 로직 (ROS 의존성 없음).
원본 LiDAR로 덕트 구간을 판단하고, 통합 설정에서는 모든 구간에서 /duct/drive를 반응형 명령으로 쓴다.
시뮬레이터 검증본(race_controller.py v1.5)의 모드 전환과 같은 규칙:
- 차선이 잘 보이는 중(lane_ok): 양옆 모두 '끊김 없는 벽'(옆 빔 90% 이상)일 때만 DUCT, 아니면 LANE
  → 구경꾼·화분을 덕트로 착각하지 않게
- 차선이 안 보이는 중: 양옆에 벽이 보이면(30% 이상) DUCT, 양옆이 비면 LANE, 한쪽만이면 유지
- /lane/ok가 False이면 그 즉시 '차선이 안 보이는 중'으로 봄 (테이프가 끝나는 덕트 입구)
- 조건이 hold 초(LANE→DUCT), hold_to_lane 초(DUCT→LANE) 이상 계속돼야 전환, 출발 직후 차선을 한 번도 못 봤으면 1초 대기
  → 덕트 출구에서 차선이 보이면 빨리 LANE으로 넘어가 차선을 넘지 않게
- 전환 순간 휘청이지 않게 조향 변화량·가감속 제한, 선택된 명령이 끊기면 정지

반복 주행 추가 (구현명세서 8장, 기존 규칙은 그대로):
- use_repeat이고, repeat_active와 repeat 명령이 최신이며, 현재 DUCT 모드와 원본 스캔의 양옆 벽이
  확인되면 repeat 명령을 고른다. repeat_in_lane은 이 구간 제한을 해제한다.
- 기본 통합 설정에서는 그 외의 반응형 명령이 양쪽 구간 모두 /duct/drive다.

lane_mode_command = 'duct'일 때는 LANE 모드에서도 /duct/drive를 고른다.
원본 LiDAR 속도 상한이 있으면 최종 출력에 적용한다."""
import math


class Params:
    def __init__(self, **kw):
        self.wall_dist = 1.2            # 옆으로 이 거리 안이면 '벽' [m]
        self.side_from_deg = 60.0       # 옆을 볼 각도 범위 (좌우 각각)
        self.side_to_deg = 120.0
        self.wall_fraction = 0.3
        self.wall_fraction_strong = 0.9
        self.hold = 0.3                 # LANE → DUCT 전환 조건 유지 시간 [s]
        self.hold_to_lane = 0.1         # DUCT → LANE 전환 조건 유지 시간 [s]
        self.lane_trust = 0.3           # 이 시간 안에 lane_ok가 있었으면 '차선이 보이는 중' [s]
        self.startup_wait = 1.0
        self.initial_mode = 'LANE'
        self.max_steer = 0.4
        self.steer_rate = 4.0           # 조향 변화 한계 [rad/s]
        self.accel = 3.0                # 가감속 한계 [m/s^2]
        self.cmd_timeout = 0.25         # follower 명령이 이보다 오래되면 정지 [s]
        self.rate_hz = 40.0
        self.duct_speed_limit = math.inf
        self.wait_for_repeat = False
        self.repeat_only = False
        self.use_repeat = False         # lap_planner 반복 주행 명령 사용 (프로파일 repeat에서 켬)
        self.repeat_in_lane = False     # repeat 프로파일에서 켜 전 구간 반복 경로 추종
        self.repeat_trust = 0.25        # 이 시간 안에 repeat_active가 true였으면 믿음 [s]
        self.lane_mode_command = 'duct'  # 카메라 구간에서도 공통 융합 스캔 명령을 사용
        for k, v in kw.items():
            if not hasattr(self, k):
                raise ValueError(f'모르는 파라미터: {k}')
            setattr(self, k, v)


def side_walls(ranges, angle_min, angle_inc, p):
    """왼쪽, 오른쪽 옆 빔 중 가까운 물체에 닿은 비율 (값이 안 들어온 빔은 제외)."""
    def frac(a0, a1):
        i0 = max(0, int((a0 - angle_min) / angle_inc))
        i1 = min(len(ranges), int((a1 - angle_min) / angle_inc))
        near = valid = 0
        for i in range(i0, i1):
            r = ranges[i]
            if not math.isfinite(r) or r <= 0.01:
                continue
            valid += 1
            if r * abs(math.sin(angle_min + i * angle_inc)) < p.wall_dist:
                near += 1
        return near / valid if valid else 0.0
    a0, a1 = math.radians(p.side_from_deg), math.radians(p.side_to_deg)
    return frac(a0, a1), frac(-a1, -a0)


def joystick_armed(joy_mode, age, timeout):
    """조이스틱 안전장치: 조이스틱이 AUTONOMOUS 모드이고 그 모드 신호가 timeout 안에 왔을 때만 자율주행을 허용.

    joy_mode = joy_teleop이 보낸 모드 문자열(없으면 None), age = 마지막 수신 후 경과 시간 [s].
    NEUTRAL/MANUAL/STOP, 조이스틱 없음·끊김(신호 끊김)이면 False → 속도 0.
    """
    return joy_mode == 'autonomous' and age < timeout


class ModeLogic:
    def __init__(self, params=None):
        self.p = params or Params()
        self.mode = self.p.initial_mode
        self.pending_since = None
        self.lane_ok_t = -1e9
        self.lane_lost = False          # 가장 최근 /lane/ok가 False였는지
        self.t_start = None
        self.speed = 0.0
        self.steer = 0.0
        self.repeat_ok_t = -1e9
        self.repeat_ok = False
        self.used_repeat = False
        self.source = 'lane' if self.mode == 'LANE' else 'duct'

    def reset_repeat_authorization(self):
        self.used_repeat = False
        self.repeat_ok_t = -1e9
        self.repeat_ok = False

    def on_repeat_active(self, now, ok):
        if ok:
            self.repeat_ok_t = now
        self.repeat_ok = bool(ok)

    def on_lane_ok(self, now, ok):
        if ok:
            self.lane_ok_t = now
        self.lane_lost = not ok

    def step(self, now, scan, duct_cmd, lane_cmd, repeat_cmd=None, speed_limit=None):
        """scan = (ranges, angle_min, angle_inc) 또는 None
        duct_cmd / lane_cmd / repeat_cmd = (속도, 조향) 또는 None(끊김) → (속도, 조향, 모드, 전환 메시지)
        고른 명령의 출처는 self.source ('duct' / 'lane' / 'repeat' / 'stop')"""
        p = self.p
        dt = 1.0 / p.rate_hz
        if self.t_start is None:
            self.t_start = now
        switched = None
        trusted = now - self.lane_ok_t < p.lane_trust and not self.lane_lost
        starting = self.lane_ok_t < -1e8 and now - self.t_start < p.startup_wait
        duct_confirmed = False
        if scan is not None and not starting and math.isfinite(scan[1]) and 0.0 < scan[2] < math.inf:
            fl, fr = side_walls(*scan, p)
            wall_threshold = p.wall_fraction_strong if trusted else p.wall_fraction
            duct_confirmed = fl >= wall_threshold and fr >= wall_threshold
            if trusted:
                want = 'DUCT' if duct_confirmed else 'LANE'
            else:
                clear = fl < p.wall_fraction and fr < p.wall_fraction
                want = 'DUCT' if duct_confirmed else 'LANE' if clear else self.mode
            if want != self.mode:
                if self.pending_since is None:
                    self.pending_since = now
                elif now - self.pending_since >= (p.hold_to_lane if want == 'LANE' else p.hold):
                    switched = f'{self.mode} → {want}'
                    self.mode, self.pending_since = want, None
            else:
                self.pending_since = None

        repeat_ok = (p.use_repeat and self.repeat_ok and now - self.repeat_ok_t < p.repeat_trust
                     and repeat_cmd is not None
                     and (p.repeat_in_lane or (self.mode == 'DUCT' and duct_confirmed)))
        if not repeat_ok and (p.repeat_only or (p.wait_for_repeat and not self.used_repeat)):
            speed_limit = 0.0
        if speed_limit == 0.0:
            cmd, self.source = (0.0, self.steer), 'stop'
        elif repeat_ok:
            self.used_repeat = True
            cmd, self.source = repeat_cmd, 'repeat'
        elif self.mode == 'DUCT' or p.lane_mode_command == 'duct':
            cmd, self.source = duct_cmd, 'duct'
            speed_limit = p.duct_speed_limit if speed_limit is None else min(speed_limit, p.duct_speed_limit)
        else:
            cmd, self.source = lane_cmd, 'lane'
        v_t, s_t = cmd if cmd is not None else (0.0, self.steer)
        s_t = max(-p.max_steer, min(p.max_steer, s_t))
        ds = p.steer_rate * dt
        self.steer = max(self.steer - ds, min(self.steer + ds, s_t))
        dv = p.accel * dt
        self.speed = max(self.speed - dv, min(self.speed + dv, v_t))
        if speed_limit is not None:
            self.speed = min(self.speed, speed_limit)
        return self.speed, self.steer, self.mode, switched
