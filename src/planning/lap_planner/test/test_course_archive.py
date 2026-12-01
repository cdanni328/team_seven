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


# ---- 지도만 저장(meta)과 build_course로 나중에 경로 만들기 ----
import os  # noqa: E402
import sys  # noqa: E402

sys.path.insert(0, os.path.dirname(__file__))
import synthetic as syn  # noqa: E402

from lap_planner import build_course  # noqa: E402
from lap_planner.course_archive import load_map, map_file_for  # noqa: E402


def synthetic_course(frac=1.0):
    """합성 타원 트랙 지도 + 주행 기록(그래프 노드 흉내)으로 만든 FrozenCourse. frac<1이면 바퀴가 안 닫힘."""
    data, res, ox, oy = syn.make_grid()
    course = FrozenCourse()
    course.grid.header.frame_id = course.reference.header.frame_id = 'map'
    course.grid.info.resolution = res
    course.grid.info.height, course.grid.info.width = data.shape
    course.grid.info.origin.position.x, course.grid.info.origin.position.y = ox, oy
    course.grid.data = data.astype(np.int8).ravel().tolist()
    pts, _, _ = syn.driven_path()
    pts = pts[::4][:max(10, int(len(pts[::4]) * frac))]           # 약 0.2 m 간격 키프레임
    for x, y in pts:
        p = PoseStamped()
        p.pose.position.x, p.pose.position.y = float(x), float(y)
        course.reference.poses.append(p)
    course.lidar_xy = [0., 1.]
    return course, pts[0]


def test_map_meta_roundtrip_and_map_file_name(tmp_path):
    course, p0 = synthetic_course()
    assert map_file_for(tmp_path / 'track.zip') == str(tmp_path / 'track.map.zip')
    meta = {'closed': False, 'start_xy': [float(p0[0]), float(p0[1])], 'min_lap_length': 15.0}
    save_course(tmp_path / 'track.map.zip', course, meta=meta)
    restored, m = load_map(tmp_path / 'track.map.zip')
    assert m == meta and len(restored.reference.poses) == len(course.reference.poses)
    with pytest.raises(KeyError):                                   # 지도 파일에는 주행 경로가 없음
        load_course(tmp_path / 'track.map.zip', 'map')


def test_build_course_from_saved_map(tmp_path):
    course, p0 = synthetic_course()
    map_file = tmp_path / 'track.map.zip'
    save_course(map_file, course, meta={'closed': True, 'start_xy': [float(p0[0]), float(p0[1])],
                                        'min_lap_length': 15.0})
    out = tmp_path / 'track.zip'
    rc = build_course.main(['build_course', '--map', str(map_file), '--profile', '',
                            '--set', 'v_cap=3.0', '--set', 'opt_timeout=30'])
    assert rc == 0
    restored, xy, speeds = load_course(out, 'map')                  # premapped가 읽는 형식
    assert len(xy) > 50 and speeds.max() <= 3.0 + 1e-6
    _, meta = load_map(out)
    assert meta['built_by'] == 'build_course' and meta['build_params']['v_cap'] == 3.0
    assert (tmp_path / 'track.png').is_file()


def test_build_course_rejects_unclosed_lap_and_missing_map(tmp_path):
    course, p0 = synthetic_course(frac=0.5)                         # 바퀴 절반만 기록 → 닫힌 바퀴 없음
    map_file = tmp_path / 'half.map.zip'
    save_course(map_file, course, meta={'closed': False, 'start_xy': [float(p0[0]), float(p0[1])]})
    assert build_course.main(['build_course', '--map', str(map_file), '--profile', '']) == 1
    assert not (tmp_path / 'half.zip').exists()
    assert build_course.main(['build_course', '--map', str(tmp_path / 'none.map.zip')]) == 1


def test_map_preview_png(tmp_path):
    from lap_planner.map_preview import map_png_for, save_map_png
    course, p0 = synthetic_course()
    course.lane_xy = [float(v) for v in np.asarray(syn.driven_path()[0][::20]).ravel()]
    png = map_png_for(tmp_path / 'track.map.zip')
    assert png == str(tmp_path / 'track.map.png')
    assert save_map_png(png, course, p0, 'keyframes 1') == png
    import cv2
    img = cv2.imread(png)
    assert img is not None and img.shape[0] > 100 and img.shape[1] > 100
