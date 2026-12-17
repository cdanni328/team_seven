"""premapped 상태 기계: MAP → 접근(APPROACH) → 정지 후 Disparity → 장애물 통과 후 MAP."""
import math

import pytest

from lap_planner.premapped import (APPROACH, DISPARITY, MAP, STOP, OdomFallback, PremappedSupervisor,
                                  SupervisorParams)

L = 25.0


def step(sup, t, status='clear', block=None, end=None, speed=1.0, station=0., lateral=0., heading=0., ready=True):
    return sup.step(t, ready, status, block, end, speed, station, lateral, heading, L)


def test_stop_until_ready_then_map():
    sup = PremappedSupervisor()
    assert step(sup, 0., ready=False)[0] == STOP
    state, cap, why = step(sup, 0.1)
    assert state == MAP and math.isinf(cap) and why


def test_blocked_approach_keeps_path_speed_until_safety_stop_then_hands_to_disparity():
    sup = PremappedSupervisor()
    step(sup, 0.)
    state, cap, _ = step(sup, 0.1, 'blocked', block=3.0, end=8.0, speed=1.5, station=5.0)
    assert state == APPROACH and math.isinf(cap)
    _, cap, _ = step(sup, 0.2, 'blocked', block=1.25, end=8.0, speed=0.4, station=6.7)
    assert math.isinf(cap)
    _, cap, _ = step(sup, 0.3, 'blocked', block=0.6, end=8.0, speed=0.35, station=7.3)
    assert math.isinf(cap)
    # 정면 안전 정지로 막힌 곳 바로 앞(near_distance 안)에서 멈춤
    state, cap, _ = step(sup, 0.4, 'blocked', block=0.5, end=8.0, speed=0.0, station=7.4)
    assert state == APPROACH and math.isinf(cap)
    state, _, _ = step(sup, 0.7, 'blocked', block=0.5, end=8.0, speed=0.0, station=7.4)
    assert state == APPROACH                                 # 0.5 s 전에는 아직 SQP 재시도
    state, cap, why = step(sup, 0.95, 'blocked', block=0.5, end=8.0, speed=0.0, station=7.4)
    assert state == DISPARITY and cap == 0.0 and 'Disparity' in why
    # SQP 회피 경로가 생기면 MAP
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
    sup = PremappedSupervisor(SupervisorParams(hold_distance=1.0, near_distance=1.2))
    step(sup, 0.)
    _, cap, _ = step(sup, 0.1, 'blocked', block=1.1, end=8.0, speed=0.35, station=6.9)
    assert math.isinf(cap)
    _, cap, _ = step(sup, 0.2, 'blocked', block=1.0, end=8.0, speed=0.3, station=7.0)
    assert cap == 0.0                                            # hold 안에서는 멈춤
    step(sup, 0.3, 'blocked', block=0.98, end=8.0, speed=0.0, station=7.0)
    state, _, _ = step(sup, 0.85, 'blocked', block=0.98, end=8.0, speed=0.0, station=7.0)
    assert state == DISPARITY                                    # near_distance 안이라 handoff_time 뒤 넘김


@pytest.fixture
def odom_fallback():
    return OdomFallback(max_time=1.0, max_distance=0.8,
                        recovery_shift=0.20, recovery_heading=math.radians(10))


def test_brief_match_loss_keeps_last_correction_until_recovery(odom_fallback):
    correction = (2., 1., 0.)
    assert odom_fallback.step(0., (0., 0., 0.), None, None, True, True)[0] is None
    assert odom_fallback.step(0.1, (0., 0., 0.), correction, 0.1, True, False) == (correction, False, '')
    assert odom_fallback.step(0.2, (0.1, 0., 0.), None, None, True, False) == (correction, True, '')
    updated = (2.05, 1., 0.)
    assert odom_fallback.step(0.4, (0.2, 0., 0.), updated, 0.4, True, False) == (updated, False, '')
    odom_fallback.reset()
    assert odom_fallback.step(0.5, (0.3, 0., 0.), None, None, True, False)[0] is None


@pytest.mark.parametrize('end_time, end_pose', [(1.0, (0.2, 0., 0.)), (0.5, (0.01, 0., 0.))])
def test_fallback_stops_at_time_or_cumulative_distance_limit(odom_fallback, end_time, end_pose):
    odom_fallback.step(0., (0., 0., 0.), (0., 0., 0.), 0., True, False)
    assert odom_fallback.step(0.2, (0.45, 0., 0.), None, None, True, False)[1] is True
    state = odom_fallback.step(end_time, end_pose, None, None, True, False)
    assert state[0] is None and '한도' in state[2]
    assert odom_fallback.step(1.1, end_pose, None, None, True, True)[0] is None


@pytest.mark.parametrize('odom, can_continue', [(None, True), ((0.3, 0., 0.), False)])
def test_fallback_needs_odom_and_permission_for_the_whole_outage(odom_fallback, odom, can_continue):
    odom_fallback.step(0., (0., 0., 0.), (0., 0., 0.), 0., True, False)
    assert odom_fallback.step(0.1, (0.15, 0., 0.), None, None, True, False)[1] is True
    assert odom_fallback.step(0.2, odom, None, None, can_continue, False)[0] is None
    assert odom_fallback.step(0.3, (0.4, 0., 0.), None, None, True, False)[0] is None


@pytest.mark.parametrize('updated', [(0.3, 0., 0.), (0., 0., math.radians(12))])
def test_large_recovery_requires_a_complete_stop(odom_fallback, updated):
    odom_fallback.step(0., (0., 0., 0.), (0., 0., 0.), 0., True, False)
    odom_fallback.step(0.1, (0.1, 0., 0.), None, None, True, False)
    assert odom_fallback.step(0.2, (0.2, 0., 0.), updated, 0.2, True, False)[0] is None
    assert odom_fallback.step(0.3, (0.3, 0., 0.), updated, 0.3, False, False)[0] is None
    assert odom_fallback.step(0.4, (0.3, 0., 0.), updated, 0.4, False, True) == (updated, False, '')


def test_fallback_does_not_handoff_to_disparity_when_blocked():
    sup = PremappedSupervisor(SupervisorParams(hold_distance=1.0))
    step(sup, 0.)
    for now in (0.1, 0.7, 1.2):
        state, cap, _ = sup.step(now, True, 'blocked', 0.5, 2.0, 0.0, 0.5, 0.0, 0.0, L,
                                 allow_disparity=False)
        assert (state, cap) == (APPROACH, 0.0)


def test_early_gap_handoff_requires_motion_localization_and_blocked_route():
    sup = PremappedSupervisor()
    step(sup, 0.)
    step(sup, .1, 'blocked', block=1.4, end=3.1)
    def tick(speed=1., status='blocked', **kwargs):
        return sup.step(.2, True, status, 1.4, 3.1, speed, 1.7, 0., 0., L,
                        early_gap=True, **kwargs)[0]
    assert tick(can_move=False) == APPROACH
    assert tick(allow_disparity=False) == APPROACH
    assert tick(speed=0.) == APPROACH
    assert tick() == DISPARITY
    assert sup.end_s == 3.1
    sup = PremappedSupervisor()
    step(sup, .1, 'blocked', block=1.4, end=3.1)
    assert tick(status='detour') == MAP


def test_unlimited_dead_reckoning_keeps_sensor_and_recovery_checks():
    fallback = OdomFallback(0., 0., 0.20, math.radians(10))
    correction = (0., 0., 0.)
    assert fallback.step(0., correction, None, None, True, True)[0] is None
    fallback.step(1., correction, correction, 1., True, True)
    pose = (30., 0., 0.)
    assert fallback.step(61., pose, None, None, True, False) == (correction, True, '')
    assert fallback.step(62., None, None, None, True, False)[0] is None
    assert fallback.step(63., pose, correction, 63., True, True) == (correction, False, '')

@pytest.mark.parametrize('status', ['clear', 'blocked'])
def test_failed_plan_hands_off_while_moving_even_if_scan_flickers(status):
    sup = PremappedSupervisor()
    step(sup, 0.)
    assert step(sup, .1, 'blocked', block=3., end=8., speed=1.5, station=5.)[0] == APPROACH
    assert sup.step(.2, True, status, None, None, 1.5, 5.1, 0., 0., L,
                    failed_obstacle_end_s=8.)[0] == DISPARITY
    assert step(sup, .3, 'clear', station=5.3)[0] == DISPARITY
    assert step(sup, 2., 'clear', station=8.6)[0] == MAP
