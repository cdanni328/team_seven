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
    for allowed, expect in ((False, 'lane'), (True, 'repeat')):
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


def test_race_done_stops():
    lg, t = duct_logic(use_repeat=True)
    t, _ = run(lg, t, 1.0, DUCT_SCAN, repeat_active=True)
    lg.on_race_done(True)
    t, (v, s, _, _) = run(lg, t, 1.0, DUCT_SCAN, repeat_active=True)
    assert lg.source == 'stop' and v == 0.0


def test_race_done_ignored_when_stop_disabled():
    lg, t = duct_logic(stop_on_done=False)
    lg.on_race_done(True)
    t, (v, _, _, _) = run(lg, t, 1.0, DUCT_SCAN)
    assert lg.source == 'duct' and v == pytest.approx(DUCT_CMD[0])


def test_lane_mode_uses_duct_command_when_lanes_are_walls():
    """lane_mode_command='duct': 카메라 구간(LANE)에서도 duct_follower 명령 (차선을 벽으로 보는 방식)."""
    lg = ModeLogic(Params(initial_mode='LANE', lane_mode_command='duct'))
    t, (v, s, mode, _) = run(lg, 0.0, 2.0, OPEN_SCAN, lane_ok=True)
    assert mode == 'LANE' and lg.source == 'duct'
    assert v == pytest.approx(DUCT_CMD[0]) and s == pytest.approx(DUCT_CMD[1])
    # 차선을 놓쳐도(lane_follower가 멈추려 해도) duct 명령으로 계속 감
    t, (v, _, mode, _) = run(lg, t, 1.0, OPEN_SCAN, lane_ok=False)
    assert mode == 'LANE' and v == pytest.approx(DUCT_CMD[0])


def test_lane_mode_duct_command_keeps_repeat_out_of_camera_section():
    lg = ModeLogic(Params(initial_mode='LANE', lane_mode_command='duct', use_repeat=True))
    t, _ = run(lg, 0.0, 2.0, OPEN_SCAN, repeat_active=True, lane_ok=True)
    assert lg.mode == 'LANE' and lg.source == 'duct'          # 카메라 구간에선 반복 경로 안 씀 (D7)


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
