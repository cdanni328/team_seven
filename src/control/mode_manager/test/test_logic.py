"""mode_manager logic 테스트 (구현명세서 8장: 반복 주행 명령 선택). 기존 DUCT/LANE 규칙은 바꾸지 않았다."""
import math

import pytest

from mode_manager.logic import ModeLogic, Params

DT = 0.025
N = 360
DUCT_SCAN = ([0.6] * N, -math.pi, 2 * math.pi / N)      # 양옆 벽 (wall_dist 1.2 안)
OPEN_SCAN = ([8.0] * N, -math.pi, 2 * math.pi / N)      # 양옆 비어 있음
DUCT_CMD = (1.0, 0.1)
LANE_CMD = (1.2, -0.1)
REPEAT_CMD = (2.0, 0.2)


def run(logic, t0, seconds, scan, repeat_cmd=REPEAT_CMD, repeat_active=None, lane_ok=None):
    """seconds 동안 40 Hz로 step. repeat_active/lane_ok가 bool이면 매 주기 그 값을 보냄."""
    t = t0
    out = None
    for _ in range(int(round(seconds / DT))):
        t += DT
        if repeat_active is not None:
            logic.on_repeat_active(t, repeat_active)
        if lane_ok is not None:
            logic.on_lane_ok(t, lane_ok)
        out = logic.step(t, scan, DUCT_CMD, LANE_CMD, repeat_cmd)
    return t, out


def duct_logic(**kw):
    """출발 대기(1 s)와 전환 대기를 지나 DUCT 모드가 된 상태."""
    lg = ModeLogic(Params(initial_mode='DUCT', **kw))
    t, out = run(lg, 0.0, 1.5, DUCT_SCAN)
    assert out[2] == 'DUCT'
    return lg, t


def test_default_ignores_repeat():
    lg, t = duct_logic()
    t, (v, s, mode, _) = run(lg, t, 2.0, DUCT_SCAN, repeat_active=True)
    assert lg.source == 'duct' and v == pytest.approx(DUCT_CMD[0]) and s == pytest.approx(DUCT_CMD[1])


def test_repeat_used_in_duct_when_active():
    lg, t = duct_logic(use_repeat=True)
    t, (v, s, mode, _) = run(lg, t, 2.0, DUCT_SCAN, repeat_active=True)
    assert mode == 'DUCT' and lg.source == 'repeat'
    assert v == pytest.approx(REPEAT_CMD[0]) and s == pytest.approx(REPEAT_CMD[1])


def test_repeat_transition_is_rate_limited():
    lg, t = duct_logic(use_repeat=True)
    lg.on_repeat_active(t + DT, True)
    v0 = lg.speed
    v, s, _, _ = lg.step(t + DT, DUCT_SCAN, DUCT_CMD, LANE_CMD, REPEAT_CMD)
    assert lg.source == 'repeat'
    assert v - v0 <= lg.p.accel * DT + 1e-9                    # 가속 제한 3 m/s²
    assert abs(s - DUCT_CMD[1]) <= lg.p.steer_rate * DT + 1e-9  # 조향 변화 제한 4 rad/s


def test_repeat_not_used_in_lane_unless_allowed():
    for allowed, expect in ((False, 'duct'), (True, 'repeat')):
        lg = ModeLogic(Params(initial_mode='LANE', use_repeat=True, repeat_in_lane=allowed))
        t, (_, _, mode, _) = run(lg, 0.0, 2.0, OPEN_SCAN, repeat_active=True, lane_ok=True)
        assert mode == 'LANE' and lg.source == expect


def test_repeat_stale_active_falls_back_within_trust_time():
    lg, t = duct_logic(use_repeat=True)
    t, _ = run(lg, t, 1.0, DUCT_SCAN, repeat_active=True)
    assert lg.source == 'repeat'
    t, _ = run(lg, t, 0.2, DUCT_SCAN)                          # active 메시지 끊김 0.2 s → 아직 믿음
    assert lg.source == 'repeat'
    t, _ = run(lg, t, 0.1, DUCT_SCAN)                          # 0.3 s > 0.25 s → 반응형
    assert lg.source == 'duct'


def test_repeat_explicit_false_falls_back_immediately():
    lg, t = duct_logic(use_repeat=True)
    t, _ = run(lg, t, 1.0, DUCT_SCAN, repeat_active=True)
    lg.on_repeat_active(t + DT, False)
    lg.step(t + DT, DUCT_SCAN, DUCT_CMD, LANE_CMD, REPEAT_CMD)
    assert lg.source == 'duct'


def test_repeat_command_timeout_falls_back():
    lg, t = duct_logic(use_repeat=True)
    t, _ = run(lg, t, 1.0, DUCT_SCAN, repeat_cmd=None, repeat_active=True)
    assert lg.source == 'duct'


def test_same_reactive_command_after_lane_to_duct_transition():
    lg = ModeLogic(Params(initial_mode='LANE'))
    t, (v, s, mode, _) = run(lg, 0.0, 2.0, OPEN_SCAN, lane_ok=True)
    assert mode == 'LANE' and lg.source == 'duct'
    assert v == pytest.approx(DUCT_CMD[0]) and s == pytest.approx(DUCT_CMD[1])
    _, (v, s, mode, _) = run(lg, t, 1.0, DUCT_SCAN, lane_ok=False)
    assert mode == 'DUCT' and lg.source == 'duct'
    assert v == pytest.approx(DUCT_CMD[0]) and s == pytest.approx(DUCT_CMD[1])


def test_repeat_requires_current_walls_even_while_mode_is_duct():
    lg, t = duct_logic(use_repeat=True)
    t, _ = run(lg, t, 1.0, DUCT_SCAN, repeat_active=True, lane_ok=False)
    assert lg.source == 'repeat'
    left_only = ([8.0] * (N // 2) + [0.6] * (N // 2), *DUCT_SCAN[1:])
    _, (_, _, mode, _) = run(lg, t, DT, left_only, repeat_active=True, lane_ok=False)
    assert mode == 'DUCT' and lg.source == 'duct'


def test_separate_lane_command_remains_available_when_enabled():
    lg = ModeLogic(Params(initial_mode='LANE', lane_mode_command='lane'))
    _, (v, s, _, _) = run(lg, 0.0, 2.0, OPEN_SCAN, lane_ok=True)
    assert lg.source == 'lane'
    assert (v, s) == pytest.approx(LANE_CMD)


def test_raw_scan_speed_limit_applies_to_repeat_and_stops_immediately():
    lg, t = duct_logic(use_repeat=True)
    t, _ = run(lg, t, 1.0, DUCT_SCAN, repeat_active=True)
    assert lg.source == 'repeat'
    v, _, _, _ = lg.step(t + DT, DUCT_SCAN, DUCT_CMD, LANE_CMD, REPEAT_CMD, speed_limit=0.4)
    assert v == pytest.approx(0.4)
    v, _, _, _ = lg.step(t + 2 * DT, None, DUCT_CMD, LANE_CMD, REPEAT_CMD, speed_limit=0.0)
    assert v == 0.0 and lg.source == 'stop'


def test_unknown_param_rejected():
    with pytest.raises(ValueError):
        Params(use_repeatt=True)


def test_joystick_armed_only_in_fresh_autonomous():
    from mode_manager.logic import joystick_armed
    assert joystick_armed('autonomous', 0.1, 0.5)
    assert not joystick_armed('autonomous', 0.6, 0.5)      # 조이스틱 신호 끊김
    for m in ('neutral', 'manual', 'stop', None):           # 처음(None)·중립·수동·긴급정지
        assert not joystick_armed(m, 0.0, 0.5)


def test_zero_limit_stops_immediately_and_ramps_after():
    """안전장치가 limit 0을 넣으면 즉시 정지, 풀리면 0부터 accel로 가속 (갑자기 튀지 않음)."""
    lg = ModeLogic(Params(accel=3.0, rate_hz=40.0, startup_wait=0.0))
    cmd = (1.0, 0.0)
    t = 0.0
    for _ in range(40):
        t += 0.025
        v, *_ = lg.step(t, None, cmd, cmd, None, 2.0)
    assert v > 0.9
    v, *_ = lg.step(t + 0.025, None, cmd, cmd, None, 0.0)
    assert v == 0.0 and lg.source == 'stop'
    v, *_ = lg.step(t + 0.05, None, cmd, cmd, None, 2.0)
    assert 0.0 < v <= 3.0 * 0.025 + 1e-9


def test_premapped_start_waits_for_first_authorized_repeat():
    p = Params(wait_for_repeat=True, use_repeat=True, repeat_in_lane=True)
    mm = ModeLogic(p)
    def step(t, limit=5.0):
        return mm.step(t, None, (2., 0.), None, (3., 0.), limit)[0]
    assert step(0.) == 0.
    mm.on_repeat_active(0.1, True)
    assert step(0.1, 0.) == 0.
    mm.on_repeat_active(0.2, False)
    assert step(0.2) == 0.
    mm.on_repeat_active(0.3, True)
    assert step(0.3) > 0 and mm.source == 'repeat'
    mm.on_repeat_active(0.4, False)
    assert step(0.4) > 0 and mm.source == 'duct'
    assert step(0.41, 0.) == 0. and mm.source == 'stop'
    mm.on_repeat_active(0.45, True)
    assert step(0.45) > 0 and mm.source == 'repeat'
    mm.reset_repeat_authorization()
    assert step(0.5) == 0. and mm.source == 'stop'


def test_repeat_only_stops_after_selected_route_becomes_invalid():
    logic = ModeLogic(Params(use_repeat=True, repeat_in_lane=True, repeat_only=True))
    logic.on_repeat_active(0., True)
    logic.step(0., DUCT_SCAN, DUCT_CMD, LANE_CMD, REPEAT_CMD)
    assert logic.source == 'repeat'
    logic.on_repeat_active(DT, False)
    speed, *_ = logic.step(DT, DUCT_SCAN, DUCT_CMD, LANE_CMD, REPEAT_CMD)
    assert speed == 0.
    assert logic.source == 'stop'


def test_disparity_cap_applies_on_first_cycle_after_fast_map():
    mode = ModeLogic(Params(wait_for_repeat=True, use_repeat=True, repeat_in_lane=True,
                            duct_speed_limit=3.0))
    mode.speed = 4.5
    mode.used_repeat = True
    speed, *_ = mode.step(0., DUCT_SCAN, (3., 0.), None, (4.5, 0.), 6.)
    assert mode.source == 'duct'
    assert speed == 3.0


REAR_WALL = ([0.6 if abs(abs(-math.pi + i * 2 * math.pi / N) - math.pi) < 0.2 else 8.0 for i in range(N)],
             -math.pi, 2 * math.pi / N)      # 바로 뒤 0.6 m에 벽 (차 뒤끝 0.40 + 0.30 안)


def _req(lg, t, seconds, request, passable, scan=OPEN_SCAN, limit=5.0):
    out = None
    for _ in range(int(round(seconds / DT))):
        t += DT
        out = lg.step_request(t, scan, DUCT_CMD, REPEAT_CMD, limit, request, passable)
    return t, out


def test_request_selects_map_approach_and_stop():
    lg = ModeLogic(Params(use_request=True))
    t, (v, s, *_) = _req(lg, 0., 1.0, 'map', False)
    assert lg.source == 'map' and v == pytest.approx(REPEAT_CMD[0]) and s == pytest.approx(REPEAT_CMD[1])
    t, _ = _req(lg, t, 0.1, 'approach', False)
    assert lg.source == 'approach'
    t, (v, *_) = _req(lg, t, 0.1, None, True)          # 요청 끊김 → 정지
    assert lg.source == 'stop' and v == 0.
    t, (v, *_) = _req(lg, t, 1.0, 'map', False, limit=0.0)   # 정면 안전 상한은 MAP에도 적용
    assert v == 0.


@pytest.mark.parametrize('drive_request', ['map', 'approach'])
def test_premapped_can_keep_map_speed_with_front_stop_enabled(drive_request):
    capped = ModeLogic(Params(use_request=True))
    _, (v, *_) = _req(capped, 0., 1.0, drive_request, False, limit=0.5)
    assert v == pytest.approx(0.5)

    uncapped = ModeLogic(Params(use_request=True, limit_map_speed=False))
    t, (v, *_) = _req(uncapped, 0., 1.0, drive_request, False, limit=0.5)
    assert v == pytest.approx(REPEAT_CMD[0])
    _, (v, *_) = _req(uncapped, t, DT, drive_request, False, limit=0.0)
    assert v == 0.0


def test_disparity_moves_only_when_passable_and_reverses_when_blocked():
    lg = ModeLogic(Params(use_request=True))
    t, (v, *_) = _req(lg, 0., 0.3, 'disparity', False)      # 넘겨받은 직후 통과 불가 → 정지
    assert lg.source == 'stop' and v == 0.
    t, (v, *_) = _req(lg, t, 0.6, 'disparity', False)       # reverse_wait 지나면 후진
    assert lg.source == 'recover' and v < 0.
    t, (v, *_) = _req(lg, t, 0.3, 'disparity', True)        # 통과 가능이 이어지면 전진
    assert lg.source == 'duct' and lg.disp_state == 'forward'
    t, (v, *_) = _req(lg, t, 1.0, 'disparity', True)
    assert v == pytest.approx(DUCT_CMD[0])
    t, (v, *_) = _req(lg, t, 0.2, 'disparity', False)       # 유지 시간이 지난 뒤 통과 불가: 0.3 s 전엔 계속 감
    assert lg.source == 'duct' and v > 0.
    t, (v, *_) = _req(lg, t, 0.2, 'disparity', False)       # 0.3 s 넘게 이어지면 정지
    assert v == 0. and lg.source == 'stop'
    t, _ = _req(lg, t, 0.1, 'disparity', True)              # 잠깐 통과 가능해진 것만으로는 다시 출발하지 않음
    assert lg.source == 'stop'
    t, _ = _req(lg, t, 0.2, 'disparity', True)
    assert lg.disp_state == 'forward' and lg.source == 'duct'
    reversed_before = lg.reversed
    t, _ = _req(lg, t, 0.2, 'map', True)                    # MAP으로 돌아가면 Disparity 단계 초기화
    assert lg.disp_state == 'wait' and lg.reversed == 0. and reversed_before > 0.


def test_disparity_reverse_has_limit_and_respects_rear():
    lg = ModeLogic(Params(use_request=True, max_reverse=0.3))
    t, _ = _req(lg, 0., 0.6, 'disparity', False)
    assert lg.source == 'recover'
    t, (v, *_) = _req(lg, t, 3.0, 'disparity', False)       # 0.3 m 후진 한도 → 정지하고 대기
    assert lg.disp_state == 'hold' and lg.source == 'stop' and lg.reversed >= 0.3
    t, _ = _req(lg, t, 0.1, 'stop', False)                  # 잠깐 정지 요청이 와도 후진 한도는 그대로
    t, _ = _req(lg, t, 1.0, 'disparity', False)
    assert lg.disp_state == 'hold' and lg.reversed >= 0.3
    t, _ = _req(lg, t, 0.3, 'disparity', True)              # 대기 중 통과 가능해지면 전진
    assert lg.disp_state == 'forward'
    lg = ModeLogic(Params(use_request=True))
    _req(lg, 0., 1.0, 'disparity', False, scan=REAR_WALL)   # 뒤에 벽 → 후진하지 않음
    assert lg.disp_state == 'hold' and lg.speed == 0.


def test_disparity_forward_blocked_reverse_loop_is_capped():
    # 전진 → 막혀 정지 → 후진 → 통과 가능 → 전진 ... 이 max_reverse_cycles번 넘게 반복되면 정지하고 대기한다.
    lg = ModeLogic(Params(use_request=True, max_reverse=10.0, max_reverse_cycles=2))
    t, _ = _req(lg, 0., 0.6, 'disparity', False)
    assert lg.source == 'recover' and lg.reverse_count == 1
    for cycle in range(2):
        t, _ = _req(lg, t, 0.3, 'disparity', True)          # 통과 가능 → 전진
        assert lg.disp_state == 'forward'
        t, _ = _req(lg, t, 1.0, 'disparity', True)          # 유지 시간(1 s)
        t, _ = _req(lg, t, 1.5, 'disparity', False)         # 막혀서 멈춘 뒤 reverse_wait
        if cycle == 0:
            assert lg.source == 'recover' and lg.reverse_count == 2
    assert lg.disp_state == 'hold' and lg.source == 'stop' and lg.reverse_count == 2
    t, _ = _req(lg, t, 0.2, 'map', True)                    # MAP으로 돌아가면 횟수도 초기화
    assert lg.reverse_count == 0


def test_disparity_keeps_going_through_flickering_passable():
    # 실차처럼 통과 가능 판정이 0.1 s마다 뒤집혀도 출발 후 1 s는 계속 가고, 그 뒤에도 0.3 s 이어진 불가에서만 멈춘다.
    lg = ModeLogic(Params(use_request=True))
    t, _ = _req(lg, 0., 0.3, 'disparity', True)
    assert lg.disp_state == 'forward'
    sources = []
    for k in range(20):                                     # 2 s 동안 0.1 s마다 뒤집힘
        t, _ = _req(lg, t, 0.1, 'disparity', k % 2 == 0)
        sources.append(lg.source)
    assert all(src == 'duct' for src in sources)
    t, (v, *_) = _req(lg, t, 0.5, 'disparity', True, limit=0.0)   # 정면 안전 정지는 유지 시간과 관계없이 적용
    assert v == 0.


def test_disparity_treats_crawl_only_speed_limit_as_blocked():
    # 정면 속도 상한이 실차가 움직일 수 있는 최저 속도보다 낮으면 전진하지 않고 후진으로 넘어간다 (ESC 데드밴드).
    lg = ModeLogic(Params(use_request=True, limit_map_speed=False, min_drive_speed=0.3))
    t, _ = _req(lg, 0., 0.3, 'disparity', True, limit=0.2)
    assert lg.disp_state != 'forward' and lg.source == 'stop'
    t, _ = _req(lg, t, 0.6, 'disparity', True, limit=0.2)
    assert lg.source == 'recover'
    t, _ = _req(lg, t, 0.5, 'disparity', True, limit=1.0)        # 물러나서 상한이 충분해지면 전진
    assert lg.disp_state == 'forward' and lg.source == 'duct'
    t, _ = _req(lg, t, 0.2, 'disparity', True, limit=0.1)        # 전진 중이라도 상한이 너무 낮으면 유지 시간과 관계없이 멈춤
    assert lg.source == 'stop'


def test_reverse_measures_extra_distance_from_latest_passable_gap():
    lg = ModeLogic(Params(use_request=True, reverse_extra_distance=0.30, reverse_wait=0.))
    t = 0.

    def tick(x, gap, scan=OPEN_SCAN, request='disparity'):
        nonlocal t
        t += DT
        lg.update_recovery_pose(t, x, 0., 0.)
        lg.step_request(t, scan, DUCT_CMD, REPEAT_CMD, 5., request, gap)
        return lg.source

    for _ in range(8):
        tick(0., False)
    assert tick(0., True) == 'recover'
    for i in range(1, 21):
        assert tick(-i * .01, True) == 'recover'
    assert tick(-.20, False) == 'recover'
    assert tick(-.20, True, REAR_WALL) == 'stop' and lg.speed == 0.
    for i in range(29):
        assert tick(-.20-i*.01, True) == 'recover'
    assert tick(-.49, True) == 'recover'
    assert tick(-.51, True) == 'duct'
    lg.disp_state = 'reverse'
    assert tick(-.51, False, request='map') == 'map'


def test_recovery_retries_with_rear_clearance_and_fresh_odom():
    lg = ModeLogic(Params(use_request=True, reverse_extra_distance=.30, max_reverse_cycles=1))
    lg.reverse_count = 3
    lg.reversed = 3.
    t, _ = _req(lg, 0., .8, 'disparity', False, scan=REAR_WALL)
    assert lg.disp_state == 'reverse' and lg.source == 'stop'
    lg.update_recovery_pose(t, 0., 0., 0.)
    t, _ = _req(lg, t, DT, 'disparity', False)
    assert lg.source == 'recover'
    t, _ = _req(lg, t, lg.p.cmd_timeout+.1, 'disparity', True)
    assert lg.source == 'stop' and lg.gap_origin is None
    lg.update_recovery_pose(t, 0., 0., 0.)
    _req(lg, t, DT, 'disparity', True)
    assert lg.source == 'recover'
