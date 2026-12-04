"""premapped 상태 기계: MAP → 감속(APPROACH) → 정지 후 Disparity → 장애물 통과 후 MAP."""
import math

import pytest

from lap_planner.premapped import APPROACH, DISPARITY, MAP, STOP, PremappedSupervisor

L = 25.0


def step(sup, t, status='clear', block=None, end=None, speed=1.0, station=0., lateral=0., heading=0., ready=True):
    return sup.step(t, ready, status, block, end, speed, station, lateral, heading, L)


def test_stop_until_ready_then_map():
    sup = PremappedSupervisor()
    assert step(sup, 0., ready=False)[0] == STOP
    state, cap, why = step(sup, 0.1)
    assert state == MAP and math.isinf(cap) and why


def test_blocked_slows_then_creeps_until_safety_stop_then_hands_to_disparity():
    sup = PremappedSupervisor()
    step(sup, 0.)
    state, cap, _ = step(sup, 0.1, 'blocked', block=3.0, end=8.0, speed=1.5, station=5.0)
    assert state == APPROACH and cap == pytest.approx(math.sqrt(2 * 1.0 * (3.0 - 1.2)))
    _, cap, _ = step(sup, 0.2, 'blocked', block=1.25, end=8.0, speed=0.4, station=6.7)
    assert cap == sup.p.approach_min_speed
    _, cap, _ = step(sup, 0.3, 'blocked', block=0.6, end=8.0, speed=0.35, station=7.3)
    assert cap == sup.p.approach_min_speed                   # stop_distance 안에서도 멈추지 않고 기어간다
    # 정면 안전 정지로 막힌 곳 바로 앞(near_distance 안)에서 멈춤
    state, cap, _ = step(sup, 0.4, 'blocked', block=0.5, end=8.0, speed=0.0, station=7.4)
    assert state == APPROACH and cap == sup.p.approach_min_speed
    state, _, _ = step(sup, 0.7, 'blocked', block=0.5, end=8.0, speed=0.0, station=7.4)
    assert state == APPROACH                                 # 0.5 s 전에는 아직 SQP 재시도
    state, cap, why = step(sup, 0.95, 'blocked', block=0.5, end=8.0, speed=0.0, station=7.4)
    assert state == DISPARITY and cap == 0.0 and 'Disparity' in why
    # SQP 경로가 생기면 감속을 풀고 MAP
    sup2 = PremappedSupervisor()
    step(sup2, 0.)
    step(sup2, 0.1, 'blocked', block=3.0, end=8.0)
    assert step(sup2, 0.2, 'detour')[0] == MAP


def test_disparity_returns_to_map_after_passing_or_on_sqp_while_stopped():
    sup = PremappedSupervisor()
    step(sup, 0.)
    step(sup, 0.1, 'blocked', block=0.5, end=8.0, speed=0.0, station=6.8)
    step(sup, 0.7, 'blocked', block=0.5, end=8.0, speed=0.0, station=6.8)
    assert sup.state == DISPARITY
    # 장애물 옆을 지나는 중이거나 경로에서 멀면 그대로
    assert step(sup, 1.0, 'clear', speed=1.0, station=8.2, lateral=0.1)[0] == DISPARITY
    assert step(sup, 1.5, 'clear', speed=1.0, station=8.8, lateral=0.35)[0] == DISPARITY
    assert step(sup, 1.6, 'clear', speed=1.0, station=8.8, lateral=0.1, heading=math.radians(30))[0] == DISPARITY
    state, cap, why = step(sup, 1.7, 'clear', speed=1.0, station=8.8, lateral=0.1)
    assert state == MAP and math.isinf(cap) and '경로 복귀' in why
    # 다시 Disparity → 후진 중(속도 < 0)에 SQP 경로가 생기면 MAP, 달리는 중이면 무시
    step(sup, 2.0, 'blocked', block=0.5, end=12.0, speed=0.0, station=10.8)
    step(sup, 2.6, 'blocked', block=0.5, end=12.0, speed=0.0, station=10.8)
    assert sup.state == DISPARITY
    assert step(sup, 2.7, 'detour', speed=0.8, station=11.0, lateral=0.3)[0] == DISPARITY
    assert step(sup, 2.8, 'detour', speed=-0.05, station=10.6)[0] == MAP


def test_lap_wraparound_for_obstacle_end():
    sup = PremappedSupervisor()
    step(sup, 0.)
    step(sup, 0.1, 'blocked', block=0.5, end=0.3, speed=0.0, station=24.0)
    step(sup, 0.7, 'blocked', block=0.5, end=0.3, speed=0.0, station=24.0)
    assert step(sup, 1.0, 'clear', station=24.9, lateral=0.0)[0] == DISPARITY   # 아직 끝(0.3) 전
    assert step(sup, 1.5, 'clear', station=0.9, lateral=0.0)[0] == MAP          # 출발선을 넘어 0.8 + 0.5 지점 지남


def test_map_stuck_hands_to_disparity_unless_joystick_holds():
    sup = PremappedSupervisor()
    step(sup, 0.)
    for t in (0.1, 0.6, 1.0):                                    # MAP인데 정면 안전 정지로 멈춤
        assert sup.step(t, True, 'detour', None, None, 0.0, 5.0, 0.0, 0.0, L, stuck_end_s=7.0)[0] == MAP
    state, _, why = sup.step(1.2, True, 'detour', None, None, 0.0, 5.0, 0.0, 0.0, L, stuck_end_s=7.0)
    assert state == DISPARITY and '진행 못 함' in why and sup.end_s == 7.0
    sup = PremappedSupervisor()
    step(sup, 0.)
    for t in (0.1, 1.0, 3.0):                                    # 조이스틱이 막고 있으면 넘기지 않음
        assert sup.step(t, True, 'clear', None, None, 0.0, 5.0, 0.0, 0.0, L, can_move=False)[0] == MAP


def test_approach_stop_far_from_obstacle_waits_longer():
    sup = PremappedSupervisor()
    step(sup, 0.)
    step(sup, 0.1, 'blocked', block=2.7, end=4.0, speed=0.0)       # 출발 직후: 아직 가속 전
    assert step(sup, 0.7, 'blocked', block=2.7, end=4.0, speed=0.0)[0] == APPROACH
    assert step(sup, 1.15, 'blocked', block=2.7, end=4.0, speed=0.0)[0] == DISPARITY   # stuck_time(1 s) 뒤


def test_hold_distance_stops_before_getting_too_close_for_sqp():
    from lap_planner.premapped import SupervisorParams
    sup = PremappedSupervisor(SupervisorParams(hold_distance=1.0, near_distance=1.2))
    step(sup, 0.)
    _, cap, _ = step(sup, 0.1, 'blocked', block=1.1, end=8.0, speed=0.35, station=6.9)
    assert cap == sup.p.approach_min_speed                       # hold 전까지는 기어감
    _, cap, _ = step(sup, 0.2, 'blocked', block=0.98, end=8.0, speed=0.3, station=7.0)
    assert cap == 0.0                                            # hold 안에서는 멈춤
    step(sup, 0.3, 'blocked', block=0.98, end=8.0, speed=0.0, station=7.0)
    state, _, _ = step(sup, 0.85, 'blocked', block=0.98, end=8.0, speed=0.0, station=7.0)
    assert state == DISPARITY                                    # near_distance 안이라 handoff_time 뒤 넘김
