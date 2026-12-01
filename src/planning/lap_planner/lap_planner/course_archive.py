"""수동 매핑 결과를 ROS 재시작 후 읽을 수 있는 단일 코스 파일로 저장한다.

- 지도 파일 (<코스>.map.zip): track-v1.cdr(지도·센서 레이어·기준 경로), map.pgm/yaml, meta.yaml(출발점, 폐합 여부)
- 코스 파일 (<코스>.zip): 지도 파일 내용 + waypoints.csv(최적 경로·목표 속도). premapped 주행이 읽는다.
지도 파일만 있으면 build_course로 나중에 경로를 다시 만들 수 있다.
"""
import io
import os
from pathlib import Path
import tempfile
import zipfile

import numpy as np
import yaml
from rclpy.serialization import deserialize_message, serialize_message
from track_slam.msg import FrozenCourse


def save_course(filename, course, result=None, meta=None):
    """지도와 속도 경로를 한 세대로 교체해 중간 파일을 주행에 쓰지 않게 한다."""
    dest = Path(filename).expanduser()
    dest.parent.mkdir(parents=True, exist_ok=True)
    grid = course.grid
    w, h = grid.info.width, grid.info.height
    cells = np.asarray(grid.data, dtype=np.int8).reshape(h, w)
    pixels = np.where(cells < 0, 205, np.where(cells >= 65, 0, 254)).astype('uint8')
    origin = grid.info.origin.position
    with tempfile.NamedTemporaryFile(dir=dest.parent, delete=False) as tmp:
        try:
            with zipfile.ZipFile(tmp, 'w', compression=zipfile.ZIP_DEFLATED) as archive:
                archive.writestr('track-v1.cdr', serialize_message(course))
                archive.writestr('map.pgm', f'P5\n{w} {h}\n255\n'.encode() + pixels[::-1].tobytes())
                archive.writestr('map.yaml', f'image: map.pgm\nresolution: {grid.info.resolution}\n'
                                 f'origin: [{origin.x}, {origin.y}, 0]\nnegate: 0\n'
                                 'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
                if meta is not None:
                    archive.writestr('meta.yaml', yaml.safe_dump(meta, allow_unicode=True, sort_keys=False))
                if result is not None:
                    csv = io.StringIO()
                    np.savetxt(csv, np.column_stack((result.path, result.speeds)), delimiter=',',
                               header='x_m,y_m,v_mps', comments='', fmt='%.9g')
                    archive.writestr('waypoints.csv', csv.getvalue())
            tmp.flush()
            os.fsync(tmp.fileno())
            os.chmod(tmp.name, 0o644)        # 임시 파일은 0600으로 만들어진다
            os.replace(tmp.name, dest)
        finally:
            Path(tmp.name).unlink(missing_ok=True)


def map_file_for(course_file):
    """코스 파일 경로 → 같은 폴더의 지도 파일 경로 (track.zip → track.map.zip)."""
    return os.path.splitext(os.path.expanduser(str(course_file)))[0] + '.map.zip'


def load_map(filename):
    """지도 파일(또는 코스 파일) → (FrozenCourse, meta dict). meta가 없던 예전 파일은 빈 dict."""
    with zipfile.ZipFile(Path(filename).expanduser()) as archive:
        course = deserialize_message(archive.read('track-v1.cdr'), FrozenCourse)
        meta = {}
        if 'meta.yaml' in archive.namelist():
            meta = yaml.safe_load(archive.read('meta.yaml')) or {}
    grid = course.grid
    if (not course.reference.poses or not np.isfinite(grid.info.resolution) or grid.info.resolution <= 0
            or not grid.info.width or not grid.info.height
            or grid.info.width * grid.info.height != len(grid.data)):
        raise ValueError('저장된 지도 또는 기준 경로 오류')
    return course, meta


def load_course(filename, frame):
    with zipfile.ZipFile(Path(filename).expanduser()) as archive:
        course = deserialize_message(archive.read('track-v1.cdr'), FrozenCourse)
        with archive.open('waypoints.csv') as csv:
            if csv.readline().strip() != b'x_m,y_m,v_mps':
                raise ValueError('웨이포인트 열 형식 오류')
            rows = np.loadtxt(csv, delimiter=',', ndmin=2)
    grid = course.grid
    if (grid.header.frame_id != frame or course.reference.header.frame_id != frame
            or not course.reference.poses or not np.isfinite(grid.info.resolution)
            or grid.info.resolution <= 0 or not grid.info.width or not grid.info.height
            or grid.info.width * grid.info.height != len(grid.data)):
        raise ValueError('저장된 지도 또는 기준 경로 오류')
    for xy in (course.lidar_xy, course.lane_xy):
        if len(xy) % 2 or not np.isfinite(xy).all():
            raise ValueError('저장된 센서 레이어 오류')
    if (not len(course.lidar_xy) or rows.shape[1] != 3 or len(rows) < 3
            or not np.isfinite(rows).all() or (rows[:, 2] <= 0).any()
            or (np.linalg.norm(np.roll(rows[:, :2], 1, axis=0) - rows[:, :2], axis=1) < 1e-6).any()):
        raise ValueError('정합점 또는 웨이포인트 위치·속도 오류')
    return course, rows[:, :2], rows[:, 2]
