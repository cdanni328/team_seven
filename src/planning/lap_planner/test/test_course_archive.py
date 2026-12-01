"""저장 코스 재시작 계약."""
from types import SimpleNamespace
import zipfile

from geometry_msgs.msg import PoseStamped
import numpy as np
import pytest
from track_slam.msg import FrozenCourse

from lap_planner.course_archive import load_course, save_course


def test_closed_course_roundtrip(tmp_path):
    course = FrozenCourse()
    course.grid.header.frame_id = course.reference.header.frame_id = 'map'
    course.grid.info.resolution = 0.05
    course.grid.info.width, course.grid.info.height = 3, 2
    course.grid.data = [-1, 0, 100, 100, 0, -1]
    course.reference.poses.append(PoseStamped())
    course.lidar_xy = [0., 1.]
    course.lane_xy = [2., 3.]
    result = SimpleNamespace(path=np.array([[0, 0], [1, 0], [0, 1]]), speeds=[1., 2., 1.5])
    path = tmp_path / 'track.zip'
    save_course(path, course)
    with pytest.raises(KeyError):
        load_course(path, 'map')
    save_course(path, course, result)
    restored, xy, speeds = load_course(path, 'map')
    assert restored.grid.info.resolution == pytest.approx(course.grid.info.resolution)
    assert restored.grid.data == course.grid.data
    assert restored.reference == course.reference
    assert restored.lidar_xy == course.lidar_xy
    assert restored.lane_xy == course.lane_xy
    np.testing.assert_allclose(xy, result.path)
    np.testing.assert_allclose(speeds, result.speeds)
    with zipfile.ZipFile(path) as archive:
        assert archive.read('map.pgm').endswith(bytes([0, 254, 205, 205, 254, 0]))
    with pytest.raises(ValueError):
        load_course(path, 'odom')
