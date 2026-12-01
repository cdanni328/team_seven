#!/usr/bin/env python3
"""save_live_map: 실행 중인 track_slam의 확정 지도를 지도 파일(<이름>.map.zip)로 저장한다.

mapping 프로필이 아닌 실행(예: profile:=safe use_slam:=true)에서도 1바퀴 뒤 track_slam이 지도를 확정하면
/map, /track_slam/lane_cells, /track_slam/reference가 latched로 나온다. 이것을 받아 build_course·premapped가
읽는 FrozenCourse 형식으로 저장한다. 센서별 레이어는 지도 셀로 근사한다:
  LiDAR 레이어 = 차선 셀이 아닌 점유 셀 중심, 카메라 차선 레이어 = 차선 셀 중심.

  source ~/team_seven/install/setup.bash
  python3 ~/team_seven/scripts/maps/save_live_map.py                     # maps/track_<월일>.map.zip
  python3 ~/team_seven/scripts/maps/save_live_map.py --out maps/my.map.zip
그다음: ros2 run lap_planner build_course --map maps/track_<월일>.map.zip
"""
import argparse
import datetime
import os
import sys
import time

import numpy as np
import rclpy
from nav_msgs.msg import GridCells, OccupancyGrid, Path
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from track_slam.msg import FrozenCourse

from lap_planner.course_archive import save_course
from lap_planner.map_preview import map_png_for, save_map_png


def main():
    ws = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ap = argparse.ArgumentParser(description='실행 중인 track_slam 확정 지도를 지도 파일로 저장')
    ap.add_argument('--out', default=os.path.join(ws, 'maps', f'track_{datetime.datetime.now():%m%d}.map.zip'))
    ap.add_argument('--timeout', type=float, default=10.0)
    ap.add_argument('--force', action='store_true', help='같은 이름 파일이 있어도 덮어쓰기')
    args = ap.parse_args()
    out = os.path.abspath(os.path.expanduser(args.out))
    if os.path.exists(out) and not args.force:
        print(f'이미 있습니다: {out} (덮어쓰려면 --force, 또는 --out 으로 다른 이름)')
        return 1

    rclpy.init()
    node = rclpy.create_node('save_live_map')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    got = {}
    node.create_subscription(OccupancyGrid, '/map', lambda m: got.__setitem__('map', m), latched)
    node.create_subscription(Path, '/track_slam/reference', lambda m: got.__setitem__('ref', m), latched)
    node.create_subscription(GridCells, '/track_slam/lane_cells', lambda m: got.__setitem__('lanes', m), latched)
    t0 = time.time()
    while time.time() - t0 < args.timeout and not ('map' in got and 'ref' in got and 'lanes' in got):
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.try_shutdown()
    if 'map' not in got or 'ref' not in got:
        print('실패: /map 또는 /track_slam/reference가 없습니다. 1바퀴를 돌아 track_slam이 지도를 확정했는지 확인하세요 '
              '(출발선 폐합이 검증돼야 reference가 나옴)')
        return 1
    grid, ref = got['map'], got['ref']
    lanes = got.get('lanes', GridCells())
    if grid.header.stamp != ref.header.stamp:
        print('경고: /map과 /reference 시각이 다릅니다 (지도가 확정 후 다시 갱신됐을 수 있음)')

    info = grid.info
    W, H, res = info.width, info.height, info.resolution
    ox, oy = info.origin.position.x, info.origin.position.y
    cells = np.asarray(grid.data, dtype=np.int16).reshape(H, W)
    lane_mask = np.zeros((H, W), bool)
    lane_xy = []
    for c in lanes.cells:
        i, j = int(np.floor((c.x - ox) / res)), int(np.floor((c.y - oy) / res))
        if 0 <= i < W and 0 <= j < H:
            lane_mask[j, i] = True
            lane_xy += [c.x, c.y]
    jj, ii = np.nonzero((cells >= 65) & ~lane_mask)
    lidar = np.c_[ox + (ii + 0.5) * res, oy + (jj + 0.5) * res]

    course = FrozenCourse()
    course.grid = grid
    course.lane_cells = lanes
    course.reference = ref
    course.lidar_xy = [float(v) for v in lidar.ravel()]
    course.lane_xy = [float(v) for v in lane_xy]
    start = [float(ref.poses[0].pose.position.x), float(ref.poses[0].pose.position.y)]
    meta = {'closed': True, 'start_xy': start, 'min_lap_length': 15.0,
            'saved_at': datetime.datetime.now().isoformat(timespec='seconds'),
            'keyframes': len(ref.poses), 'source': 'save_live_map (online track_slam 확정 지도)',
            'layers': 'approximated from map cells'}
    save_course(out, course, meta=meta)
    save_map_png(map_png_for(out), course, start, f'keyframes {len(ref.poses)} (saved from live track_slam)')
    print(f'지도 저장: {out}\n  지도 {W}x{H} ({W * res:.1f} x {H * res:.1f} m), 기준 경로 {len(ref.poses)}점, '
          f'LiDAR 점 {len(lidar)}개, 차선 점 {len(lane_xy) // 2}개\n미리보기: {map_png_for(out)}')
    print(f'경로 만들기: ros2 run lap_planner build_course --map {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
