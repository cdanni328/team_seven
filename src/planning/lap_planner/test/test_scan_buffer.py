from collections import deque
from types import SimpleNamespace

from rclpy.time import Time
from tf2_ros import TransformException

from lap_planner.node import LapPlanner


def test_latest_transformable_scan_and_expiry():
    def stamp(ms):
        return Time(nanoseconds=ms * 1_000_000)

    ready = {100, 150}
    def project(msg, frame, when):
        assert frame == 'odom' and when == stamp(msg)
        if msg not in ready:
            raise TransformException('TF pending')
        return msg

    scans = deque((stamp(ms), ms) for ms in (100, 150, 200))
    state = SimpleNamespace(pending_scans=scans, project_scan=project,
                            odom_frame='odom', age_since=LapPlanner.age_since,
                            scan_max_age=0.5)
    LapPlanner.update_saved_scan(state, stamp(205))
    assert state.scan_xy == 150
    assert list(scans) == [(stamp(200), 200)]
    ready.add(200)
    LapPlanner.update_saved_scan(state, stamp(215))
    assert state.scan_stamp == stamp(200) and not scans

    scans.append((stamp(250), 250))
    ready.add(250)
    LapPlanner.update_saved_scan(state, stamp(750))
    assert state.scan_stamp == stamp(200) and not scans
