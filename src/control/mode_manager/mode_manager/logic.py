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
        # premapped: lap_planner 요청(/lap_planner/request)대로 명령을 고른다 (step_request).
        #   map·approach → MAP 명령, stop → 정지, disparity → 통과 가능하면 Disparity 전진,
        #   멈춘 채 통과 불가면 천천히 곧게 후진하며 통과 가능해질 때까지 확인한다.
        self.use_request = False
        self.limit_map_speed = True    # MAP·APPROACH에 원본 LiDAR의 양수 속도 상한 적용 (0은 항상 정지)
        self.request_timeout = 0.5      # 요청이 이보다 오래되면 정지 [s]
        self.reverse_extra_distance = 0.0  # distance after a passable gap first appears [m]
        self.reverse_wait = 0.5         # Disparity에서 멈춘 채 통과 불가가 이만큼 이어지면 후진 [s]
        self.reverse_speed = 0.3        # [m/s]
        self.max_reverse = 1.0          # Disparity 한 번에 후진할 수 있는 거리 합 [m]
        self.max_reverse_cycles = 3     # 한 번의 Disparity에서 후진을 시작할 수 있는 횟수 (전진→막힘→후진 반복 방지)
        # Disparity로 출발하면 disparity_commit 동안은 통과 불가 판정이 나와도 계속 간다 (정면 안전 정지는 그대로).
        # 그 뒤에도 통과 불가가 unpassable_time 동안 이어질 때만 멈춘다. 실차에서 통과 가능 판정이 0.05~0.3 s 간격으로
        # 뒤집혀(Disparity 조향이 좌우 끝을 오감) 전진·정지가 초당 여러 번 바뀌며 거의 움직이지 못했다.
        self.disparity_commit = 1.0     # [s]
        # 정면 속도 상한이 이보다 낮으면 Disparity에서는 막힌 것으로 본다 [m/s]. 실차는 0.25 m/s 안팎 명령으로는
        # 움직이지 않아(ESC 데드밴드), 정면 정지 바로 앞에서 0.05~0.24 m/s 명령이 이어지며 후진으로도 못 넘어갔다 (1204_1758)
        self.min_drive_speed = 0.0
        self.unpassable_time = 0.3      # [s]
        self.passable_confirm = 0.15    # 통과 가능이 이만큼 이어져야 전진 [s]
        self.passable_timeout = 0.25    # /duct/passable이 이보다 오래되면 통과 불가로 본다 [s]
        self.rear_offset = 0.40         # LiDAR에서 차 뒤끝까지 [m] (이 안쪽 반사점은 차체로 보고 무시)
        self.rear_margin = 0.30         # 차 뒤끝 뒤로 이 거리 안에 반사점이 있으면 후진하지 않음 [m]
        self.rear_half_width = 0.20     # 뒤쪽 확인 폭의 절반 [m]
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


def rear_clear(scan, p):
    """차 뒤끝에서 rear_margin 안, 좌우 rear_half_width 안에 반사점이 없으면 True. 스캔이 없으면 False."""
    if scan is None:
        return False
    ranges, angle_min, angle_inc = scan
    near, far = -p.rear_offset, -(p.rear_offset + p.rear_margin)
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0.01:
            continue
        a = angle_min + i * angle_inc
        x, y = r * math.cos(a), r * math.sin(a)
        if far <= x <= near and abs(y) < p.rear_half_width:
            return False
    return True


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
        self.notice = None              # 이번 주기에 노드가 로그로 남길 알림
        self.disp_state = 'wait'        # Disparity 단계: wait(정지, 통과 확인) / forward / reverse / hold
        self.disp_since = None          # 통과 불가로 멈춘 시각
        self.pass_since = None          # 통과 가능이 시작된 시각
        self.forward_since = None       # Disparity 전진을 시작한 시각
        self.blocked_since = None       # 전진 중 통과 불가가 시작된 시각
        self.reversed = 0.0             # 이번 Disparity에서 후진한 거리 합 [m]
        self.odom_pose = None
        self.odom_time = -math.inf
        self.gap_origin = None
        self.reverse_count = 0          # 이번 Disparity에서 후진을 시작한 횟수

    def update_recovery_pose(self, now, x, y, heading):
        if not all(map(math.isfinite, (now, x, y, heading))):
            self.gap_origin = self.odom_pose = None
            return
        if self.odom_pose is not None:
            dt = now - self.odom_time
            jump = math.hypot(x - self.odom_pose[0], y - self.odom_pose[1])
            if dt > self.p.cmd_timeout or jump > self.p.reverse_speed * max(dt, 0.) * 3 + 0.05:
                self.gap_origin = None
        self.odom_pose = (x, y, heading)
        self.odom_time = now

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

    def step(self, now, scan, duct_cmd, lane_cmd, repeat_cmd=None, speed_limit=None, armed=True):
        """scan = (ranges, angle_min, angle_inc) 또는 None
        duct_cmd / lane_cmd / repeat_cmd = (속도, 조향) 또는 None(끊김) → (속도, 조향, 모드, 전환 메시지)
        speed_limit = 원본 LiDAR 정면 속도 상한 (0 = 정지), armed = 조이스틱 허용
        고른 명령의 출처는 self.source ('duct' / 'lane' / 'repeat' / 'stop')"""
        p = self.p
        dt = 1.0 / p.rate_hz
        self.notice = None
        if not armed:
            speed_limit = 0.0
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

    def step_request(self, now, scan, duct_cmd, repeat_cmd, speed_limit, request, passable, armed=True):
        """premapped (use_request): lap_planner 요청대로 명령을 고른다 → (속도, 조향, 모드, None).
        request: 'map' / 'approach' / 'disparity' / 'stop' 또는 None(끊김). passable: Disparity 통과 가능(/duct/passable).
        speed_limit: 원본 LiDAR 정면 속도 상한 (0 = 안전 정지). 후진할 때는 대신 뒤쪽을 확인한다."""
        p = self.p
        dt = 1.0 / p.rate_hz
        self.notice = None
        front_blocked = speed_limit is not None and speed_limit <= 0.0
        preview_approach = request == 'approach_gap'
        if preview_approach:
            request = 'approach'
        if request in ('map', 'approach'):         # MAP으로 돌아갔을 때만 초기화 (잠깐의 정지 요청에는 후진 한도 유지)
            if self.disp_state != 'wait' or self.reversed or self.reverse_count:
                self.disp_state, self.disp_since, self.pass_since, self.reversed = 'wait', None, None, 0.0
                self.reverse_count = 0
        if request != 'disparity':
            preconfirm = (preview_approach and armed and passable and duct_cmd is not None
                          and speed_limit is not None and speed_limit >= p.min_drive_speed)
            self.pass_since = (now if self.pass_since is None else self.pass_since) if preconfirm else None
        if request != 'disparity' or not armed:
            self.gap_origin = None
        if not armed or request in (None, 'stop'):
            cmd, self.source, limit = (0.0, self.steer), 'stop', 0.0
        elif request in ('map', 'approach'):
            cmd, self.source = (repeat_cmd or (0.0, self.steer)), request
            limit = speed_limit if p.limit_map_speed or front_blocked else None
            if repeat_cmd is None:
                self.source = 'stop'
        else:
            crawl_only = speed_limit is not None and speed_limit < p.min_drive_speed
            cmd, limit = self.disparity_step(now, scan, duct_cmd, speed_limit, passable, front_blocked or crawl_only)
        v_t, s_t = cmd
        s_t = max(-p.max_steer, min(p.max_steer, s_t))
        ds = p.steer_rate * dt
        self.steer = max(self.steer - ds, min(self.steer + ds, s_t))
        dv = p.accel * dt
        self.speed = max(self.speed - dv, min(self.speed + dv, v_t))
        if limit is not None:
            self.speed = min(self.speed, limit)
        if p.reverse_extra_distance > 0 and self.source == 'stop' and self.speed < 0:
            self.speed = 0.0
        if self.source == 'recover':
            self.reversed += abs(self.speed) * dt
        return self.speed, self.steer, self.mode, None

    def disparity_step(self, now, scan, duct_cmd, speed_limit, passable, front_blocked):
        """Disparity 단계 → (명령, 속도 상한). 멈춘 상태에서 넘겨받으므로 통과 가능할 때만 전진한다."""
        p = self.p
        ok = bool(passable) and not front_blocked and duct_cmd is not None
        if ok:
            self.pass_since = now if self.pass_since is None else self.pass_since
        else:
            self.pass_since = None
        confirmed = ok and now - self.pass_since >= p.passable_confirm
        stopped = abs(self.speed) < 0.05
        state = self.disp_state
        if state == 'forward':
            if ok or duct_cmd is None:
                self.blocked_since = None
            else:
                self.blocked_since = now if self.blocked_since is None else self.blocked_since
            if self.forward_since is None:          # 통과 불가로 멈춘 뒤: 통과 가능이 이어져야 다시 출발 (새 유지 시간)
                keep_going = confirmed
                if confirmed:
                    self.forward_since, self.blocked_since = now, None
            else:
                committed = now - self.forward_since < p.disparity_commit
                keep_going = duct_cmd is not None and not front_blocked and (
                    ok or committed or now - self.blocked_since < p.unpassable_time)
            if not keep_going:
                self.forward_since = None
                # 출발 후 disparity_commit이 지났고 통과 불가가 unpassable_time 동안 이어지면 멈춘다 (정면 안전 정지는
                # 정면 통로만 봐서 옆 박스는 못 막는다). 멈춘 채 reverse_wait 동안 이어지면 후진하며 다시 확인한다.
                if stopped:
                    self.disp_since = now if self.disp_since is None else self.disp_since
                    if now - self.disp_since >= p.reverse_wait:
                        state = self._start_reverse(scan, '전진 중 막혀 정지')
                if state == 'forward':
                    self.source = 'stop'
                    return (0.0, self.steer), 0.0
            else:
                self.disp_since = None
        elif state == 'reverse' and p.reverse_extra_distance > 0:
            fresh = self.odom_pose is not None and now - self.odom_time <= p.cmd_timeout
            if not fresh or not ok:
                self.gap_origin = None
            elif self.gap_origin is None:
                self.gap_origin = self.odom_pose
            if self.gap_origin is not None and confirmed:
                x, y, heading = self.gap_origin
                backed = ((x - self.odom_pose[0]) * math.cos(heading)
                          + (y - self.odom_pose[1]) * math.sin(heading))
                if backed >= p.reverse_extra_distance:
                    state = 'forward'
                    self.notice = f'통과 가능 지점에서 {backed:.2f} m 추가 후진 → Disparity 전진'
        elif state == 'reverse':
            if confirmed:
                state = 'forward'
                self.notice = f'후진 {self.reversed:.2f} m 뒤 통과 가능 → Disparity 전진'
            elif self.reversed >= p.max_reverse or not rear_clear(scan, p):
                state = 'hold'
                why = f'{self.reversed:.2f} m 후진 한도' if self.reversed >= p.max_reverse else '뒤쪽 장애물'
                self.notice = f'Disparity 통과 불가, {why} → 정지하고 통과 가능 대기'
        else:                                   # wait (넘겨받은 직후) / hold (후진 한도)
            if confirmed:
                state = 'forward'
                self.notice = 'Disparity 통과 가능 → 전진'
            elif state == 'wait':
                self.disp_since = now if self.disp_since is None else self.disp_since
                if now - self.disp_since >= p.reverse_wait:
                    state = self._start_reverse(scan, '넘겨받았는데 통과 불가')
        if state != self.disp_state and state != 'forward':
            self.disp_since = None
        if state == 'forward' and self.disp_state != 'forward':
            self.forward_since, self.blocked_since, self.disp_since = now, None, None
        self.disp_state = state
        if state == 'forward':
            self.source = 'duct'
            limit = p.duct_speed_limit if speed_limit is None else min(speed_limit, p.duct_speed_limit)
            return (duct_cmd or (0.0, self.steer)), limit
        if state == 'reverse':
            if p.reverse_extra_distance > 0 and (
                    self.odom_pose is None or now - self.odom_time > p.cmd_timeout or not rear_clear(scan, p)):
                self.source = 'stop'
                return (0.0, self.steer), 0.0
            self.source = 'recover'
            return (-p.reverse_speed, 0.0), None
        self.source = 'stop'
        return (0.0, self.steer), 0.0

    def _start_reverse(self, scan, why):
        if self.p.reverse_extra_distance > 0:
            self.gap_origin = None
            self.reverse_count += 1
            self.notice = f'Disparity {why} → 후방 확인하며 후진 ({self.reverse_count}번째)'
            return 'reverse'
        if self.reverse_count >= self.p.max_reverse_cycles:
            self.notice = f'Disparity {why}, 후진을 이미 {self.reverse_count}번 시작함 → 반복 방지로 정지하고 대기'
            return 'hold'
        if self.reversed < self.p.max_reverse and rear_clear(scan, self.p):
            self.reverse_count += 1
            self.notice = f'Disparity {why} → 천천히 후진하며 통과 가능 확인 ({self.reverse_count}번째)'
            return 'reverse'
        self.notice = f'Disparity {why}, 후진 불가(한도 또는 뒤쪽 장애물) → 정지'
        return 'hold'
