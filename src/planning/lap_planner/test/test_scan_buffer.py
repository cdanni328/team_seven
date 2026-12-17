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


def test_repeated_localization_heartbeat_allows_new_tf_after_recovery():
    from geometry_msgs.msg import TransformStamped
    from std_msgs.msg import Bool

    from rclpy.clock import ClockType
    clock = SimpleNamespace(now=lambda: Time(seconds=1, clock_type=ClockType.ROS_TIME))
    tf = TransformStamped()
    tf.transform.rotation.w = 1.
    state = SimpleNamespace(get_clock=lambda: clock, localization_ok=False,
                            tf_buffer=SimpleNamespace(lookup_transform=lambda *args: tf),
                            map_frame='map', odom_frame='odom', age_since=LapPlanner.age_since,
                            odom_fallback=SimpleNamespace(lost=True), localization_max_age=0.5)
    LapPlanner.on_localization(state, Bool(data=True))
    clock.now = lambda: Time(seconds=1.2, clock_type=ClockType.ROS_TIME)
    LapPlanner.on_localization(state, Bool(data=True))
    tf.header.stamp = Time(seconds=.99).to_msg()
    assert LapPlanner.map_correction(state, clock.now()) is None
    tf.header.stamp = Time(seconds=1.1).to_msg()
    assert LapPlanner.map_correction(state, clock.now()) == (0., 0., 0.)
