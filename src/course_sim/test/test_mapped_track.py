from types import SimpleNamespace

import numpy as np
from geometry_msgs.msg import PoseStamped
from track_slam.msg import FrozenCourse

from course_sim.mapped_track import MappedTrack
from lap_planner.course_archive import save_course


def test_sensor_layers_and_closed_route(tmp_path):
    course = FrozenCourse()
    grid = course.grid
    grid.header.frame_id = course.reference.header.frame_id = 'map'
    grid.info.width = grid.info.height = 6
    grid.info.resolution = 1.
    grid.data = [100] * 36
    start = PoseStamped()
    start.pose.position.x, start.pose.position.y = 1., 2.
    start.pose.orientation.w = 1.
    course.reference.poses.append(start)
    course.lidar_xy = [2.5, 4.5]
    course.lane_xy = [2., 2.5, 2., 1.5]
    result = SimpleNamespace(path=[[1., 2.], [4., 2.], [4., 5.], [1., 5.]], speeds=[1.] * 4)
    filename = tmp_path / 'course.zip'
    save_course(filename, course, result)
    track = MappedTrack(filename)
    assert track.grid[4, 2] and track.grid.sum() == 1
    assert track.start_pose == (1., 2., 0.)
    for s in (.2, 3.5, 8., 11.8):
        x, y, _ = track.offset_point(s, .1)
        np.testing.assert_allclose(track.project(x, y), (s, .1))
    assert track.crosses_lane(1., .4, .15)
    assert track.crosses_lane(1., -.4, .15)
    assert not track.crosses_lane(1., 0., .15)
