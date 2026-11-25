"""track.py 테스트: 좌표 변환 왕복, 구간, 박스, 점유 격자."""
import numpy as np

from course_sim.track import Track


def test_project_inverts_offset_point():
    t = Track()
    for s in np.linspace(0.0, t.L - 0.01, 200):
        for d in (-0.6, 0.0, 0.6):
            x, y, _ = t.offset_point(s, d)
            s2, d2 = t.project(np.array([x]), np.array([y]))
            ds = (s2[0] - s + t.L / 2) % t.L - t.L / 2
            assert abs(ds) < 1e-6 and abs(d2[0] - d) < 1e-6, (s, d, s2, d2)


def test_camera_section_curved_with_gap_before_pipes():
    t = Track()                                                    # 기본: s −2.0 ~ 커브 35%, 간격 0.3 m
    assert t.in_camera(0.0) and t.in_camera(t.L - 1.5)             # 출발선 앞뒤
    assert t.in_camera(t.half_s + 1.0)                             # 오른쪽 커브 안쪽까지 차선
    assert not t.in_camera(15.0)
    assert not t.has_pipe(0.0) and not t.has_pipe(t.half_s + 1.0)
    assert not t.has_pipe(t.cam_end + 0.2)                         # 테이프 끝과 파이프 사이 간격
    assert t.has_pipe(t.cam_end + 0.4) and t.has_pipe(15.0)
    assert not t.has_pipe(t.cam_start - 0.2) and t.has_pipe(t.cam_start - 0.4)
    assert 0.24 < t.cam_len / t.L < 0.32                           # 카메라 구간 ≈ 1/4
    t0 = Track(pipe_gap=0.0)
    assert t0.has_pipe(t0.cam_end + 0.01) and not t0.has_pipe(t0.cam_end - 0.01)


def test_lane_ranges_wrap_start_line():
    t = Track()
    rng = t.lane_ranges()
    assert len(rng) == 2 and abs(sum(b - a for a, b in rng) - t.cam_len) < 1e-9


def test_random_boxes_in_lidar_section_spaced():
    for seed in range(20):
        t = Track(box_seed=seed)
        ss = sorted(s for s, _ in t.boxes)
        assert len(ss) == 3 and min(np.diff(ss)) >= 5.0
        assert all(t.has_pipe(s) and not t.in_camera(s) for s in ss)
    assert all(Track().has_pipe(s) for s, _ in Track().boxes)      # 고정 배치도 LiDAR 구간


def test_occupancy_walls_and_boxes():
    t = Track()
    g, x0, y0, res = t.occupancy()

    def occ(x, y):
        return g[int((y - y0) / res), int((x - x0) / res)]
    assert not occ(0.0, -t.R)                                      # 출발점 (빈 통로)
    assert not occ(0.0, -t.R - 0.87)                               # 카메라 구간엔 파이프 없음
    xc, yc, _ = t.offset_point(t.half_s + 1.0, -0.87)
    assert not occ(xc, yc)                                         # 커브 안쪽 카메라 구간도 파이프 없음
    x, y, _ = t.offset_point(15.0, 0.0)
    xw, yw, _ = t.offset_point(15.0, 0.87)
    assert not occ(x, y) and occ(xw, yw)                           # 위 직선 파이프
    bx, by, _ = t.offset_point(*t.boxes[0])
    assert occ(bx, by)
