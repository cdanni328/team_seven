"""build_course: 저장된 지도 파일(<코스>.map.zip)로 주행 경로·목표 속도를 다시 만들어 코스 파일(<코스>.zip)로 저장한다.

매핑 중 경로 생성이 실패·시간 초과됐거나, 파라미터(v_cap, 여유 거리 등)를 바꿔 경로만 새로 만들 때 쓴다.
ROS 노드를 띄우지 않으므로 차량 없이 노트북에서도 돌릴 수 있다 (워크스페이스 setup.bash만 필요).

  ros2 run lap_planner build_course                                   # 기본: <워크스페이스>/maps/track.map.zip
  ros2 run lap_planner build_course --map maps/track.map.zip --out maps/track.zip
  ros2 run lap_planner build_course --set v_cap=3.0 --set safety_margin=0.15
  ros2 run lap_planner build_course --params my_lap_planner.yaml       # 노드 이름 lap_planner의 ros__parameters

파라미터는 lap_planner 패키지 config/lap_planner.yaml → course_bringup 프로필(--profile, 기본 mapping) →
--params 파일들 → --set 순서로 덮어쓴다 (lap_planner_node가 매핑 때 쓰는 값과 같게 시작한다).
성공하면 코스 파일과 미리보기 PNG(<코스>.png)를 저장한다. premapped 주행은 코스 파일을 읽는다.
"""
import argparse
import datetime
import os
import sys

import numpy as np
import yaml

from lap_planner.build import BuildError, build_params_from, build_repeat_path
from lap_planner.corridor import GridMap
from lap_planner.course_archive import load_map, save_course
from lap_planner.map_preview import save_course_png
from lap_planner.reference import lap_from_graph


def workspace_root():
    """설치 경로(<ws>/install/lap_planner/...)에서 워크스페이스 루트를 찾는다. 못 찾으면 현재 폴더."""
    try:
        from ament_index_python.packages import get_package_prefix
        prefix = os.path.realpath(get_package_prefix('lap_planner'))      # <ws>/install/lap_planner
        ws = os.path.dirname(os.path.dirname(prefix))
        if os.path.isdir(os.path.join(ws, 'src')):
            return ws
    except Exception:  # noqa: BLE001
        pass
    return os.getcwd()


def ros_params(path, node='lap_planner'):
    with open(path, encoding='utf-8') as f:
        d = yaml.safe_load(f) or {}
    for key in (node, '/' + node, '/**'):
        if isinstance(d.get(key), dict) and isinstance(d[key].get('ros__parameters'), dict):
            return d[key]['ros__parameters']
    return {}


def share_file(pkg, *rel):
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory(pkg), *rel)
        return p if os.path.isfile(p) else None
    except Exception:  # noqa: BLE001
        return None


def load_params(args):
    params, sources = {}, []
    for path in [share_file('lap_planner', 'config', 'lap_planner.yaml'),
                 share_file('course_bringup', 'config', 'profiles', f'{args.profile}.yaml') if args.profile else None,
                 *args.params]:
        if path:
            params.update(ros_params(path))
            sources.append(path)
    for kv in args.set:
        k, _, v = kv.partition('=')
        if not _:
            raise SystemExit(f'--set 형식 오류: {kv} (예: --set v_cap=3.0)')
        params[k.strip()] = yaml.safe_load(v)
        sources.append(f'--set {kv}')
    return params, sources


def lane_distance(path, lane_xy, ds=0.02):
    """닫힌 경로를 ds 간격으로 본 저장 차선 점까지의 최소 거리 → (거리, 그 경로 위치) 또는 차선이 없으면 None."""
    from scipy.spatial import cKDTree
    from lap_planner.reference import resample_closed
    lanes = np.asarray(lane_xy, dtype=float).reshape(-1, 2)
    if not len(lanes):
        return None
    dense, _ = resample_closed(np.asarray(path, dtype=float), ds)
    dist, _ = cKDTree(lanes).query(dense)
    k = int(np.argmin(dist))
    return float(dist[k]), dense[k]


def main(argv=None):
    ws = workspace_root()
    ap = argparse.ArgumentParser(description='저장된 지도로 주행 경로·목표 속도를 다시 만든다')
    ap.add_argument('--map', default=os.path.join(ws, 'maps', 'track.map.zip'), help='지도 파일 (.map.zip)')
    ap.add_argument('--out', help='코스 파일 (기본: 지도 파일 이름에서 .map 를 뺀 것)')
    ap.add_argument('--profile', default='mapping', help="course_bringup 프로필 이름 ('' 이면 안 씀)")
    ap.add_argument('--params', action='append', default=[], help='추가 파라미터 yaml (여러 번 가능)')
    ap.add_argument('--set', action='append', default=[], metavar='KEY=VALUE', help='파라미터 하나 덮어쓰기')
    ap.add_argument('--free-start', action='store_true',
                    help='출발점 앞뒤를 매핑 궤적에 고정하지 않음 (매핑을 벽에 붙어 시작해 여유 거리가 부족할 때). '
                         'premapped 출발 직후 경로와 차 위치가 조금 어긋날 수 있다')
    ap.add_argument('--minimum-curvature', action='store_true', help='최소 곡률 경로 생성 (기본은 센터라인)')
    ap.add_argument('--allow-reference', action='store_true',
                    help='SLSQP 최적화가 실패해 기준선을 쓴 경로도 저장 (기본은 저장하지 않음)')
    try:
        from rclpy.utilities import remove_ros_args
        argv = remove_ros_args(sys.argv if argv is None else argv)[1:]
    except ImportError:
        argv = sys.argv[1:] if argv is None else argv
    args = ap.parse_args(argv)

    map_file = os.path.abspath(os.path.expanduser(args.map))
    out = os.path.abspath(os.path.expanduser(args.out)) if args.out else (
        map_file[:-len('.map.zip')] + '.zip' if map_file.endswith('.map.zip') else os.path.splitext(map_file)[0] + '.course.zip')
    if not os.path.isfile(map_file):
        print(f'지도 파일이 없습니다: {map_file}\n  매핑(profile:=mapping)으로 먼저 만들거나 --map 으로 지정하세요')
        return 1

    course, meta = load_map(map_file)
    params, sources = load_params(args)
    bp = build_params_from(lambda k, d: params.get(k, d))
    min_lap = float(params.get('min_lap_length', meta.get('min_lap_length', 15.0)))
    graph = np.array([(p.pose.position.x, p.pose.position.y) for p in course.reference.poses], dtype=float)
    start = meta.get('start_xy') or graph[0].tolist()
    p0 = np.asarray(start, dtype=float)

    print(f'지도: {map_file}')
    print(f'  저장 {meta.get("saved_at", "?")}, 출발선 폐합 {"검증됨" if meta.get("closed", True) else "검증 안 됨 (초안)"}, '
          f'기준 경로 {len(graph)}점, 출발점 ({p0[0]:.2f}, {p0[1]:.2f})')
    print('파라미터: ' + ' → '.join(os.path.basename(s) if os.path.isfile(s) else s for s in sources))
    print(f'  v_cap {bp.v_cap} m/s, a_lat {bp.a_lat}, 여유 {bp.margin:.2f} m (차 반폭 {bp.car_half_width} + {bp.safety_margin}), '
          f'opt_timeout {bp.opt_timeout} s, min_lap_length {min_lap} m')
    if not meta.get('closed', True):
        print('경고: 출발선 폐합이 검증되지 않은 초안 지도입니다. 경로가 만들어져도 지도에 이음매 어긋남이 있을 수 있습니다')

    lap = lap_from_graph(graph, p0, min_lap)
    if lap is None:
        print('실패: 기준 경로에서 출발점으로 돌아오는 닫힌 한 바퀴를 찾지 못했습니다 '
              f'(한 바퀴 {min_lap} m 이상 돈 뒤 출발점 1.5 m 안으로 돌아와야 함)')
        return 1
    try:
        res = build_repeat_path(lap, p0, GridMap.from_msg(course.grid), bp,
                                start_xy=None if args.free_start else graph[0],
                                centerline=not args.minimum_curvature)
    except BuildError as e:
        print(f'실패: {e}')
        if '수동 출발 궤적' in str(e):
            print('  매핑을 벽에 붙어 시작해 출발 구간 여유가 부족합니다. 다시 매핑하거나 --free-start 로 시도하세요')
        return 1
    i = res.info
    print(f'경로 생성: {i["t_total"]:.1f} s ({"기준선 사용 (최적화 실패)" if i["used_reference"] else "SLSQP"}), '
          f'바퀴 길이 {i["lap_length"]:.1f} m, 최소 여유 {i["min_clearance"]:.3f} m, '
          f'최대 곡률 {i["max_curvature"]:.2f} 1/m, 속도 {i["v_min"]:.2f}~{i["v_max"]:.2f} m/s')
    # premapped 추종기는 카메라 차선 경계와 lane_check_margin보다 가까워지면 MAP을 해제한다.
    # 저장된 차선 점까지의 거리로 미리 확인해, 처음부터 해제될 구간을 알려 준다.
    lane_check = float(params.get('lane_check_margin', bp.car_half_width + 0.05))
    lane_gap = lane_distance(res.path, course.lane_xy)
    if lane_gap is not None:
        print(f'  경로-차선 최소 거리 {lane_gap[0]:.3f} m (위치 {lane_gap[1][0]:.2f}, {lane_gap[1][1]:.2f}), '
              f'추종기 차선 여유 기준 {lane_check:.2f} m')
        if lane_gap[0] < lane_check:
            print(f'경고: 경로가 차선 여유 기준({lane_check:.2f} m)보다 차선에 가깝습니다. 그 구간에서 MAP이 해제됩니다 '
                  '(safety_margin을 키우거나 lane_check_margin을 확인)')
    if i['used_reference'] and not args.allow_reference:
        print('저장하지 않음: 최적화가 실패해 기준선을 썼습니다. 그대로 쓰려면 --allow-reference, '
              '또는 --set opt_timeout=120 등으로 다시 시도하세요')
        return 1
    new_meta = dict(meta)
    new_meta.update({'start_xy': [float(p0[0]), float(p0[1])], 'built_by': 'build_course',
                     'path_type': 'minimum_curvature' if args.minimum_curvature else 'centerline',
                     'free_start': bool(args.free_start),
                     'built_at': datetime.datetime.now().isoformat(timespec='seconds'),
                     'build_params': {k: float(getattr(bp, k)) for k in
                                      ('v_cap', 'a_lat', 'a_acc', 'a_dec', 'car_half_width', 'safety_margin',
                                       'max_steer', 'wheelbase', 'opt_timeout')}})
    save_course(out, course, res, meta=new_meta)
    print(f'코스 저장 완료: {out}')
    png = save_course_png(os.path.splitext(out)[0] + '.png', course.grid, res.path, res.speeds, p0)
    if png:
        print(f'미리보기: {png}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
