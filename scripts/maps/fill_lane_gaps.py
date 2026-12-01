#!/usr/bin/env python3
"""fill_lane_gaps: 지도 파일(<코스>.map.zip)에서 차선·벽 경계가 끊긴 구간을 주행 궤적을 따라 이어 채운다.

카메라가 차선을 못 본 구간(어두운 바닥 등)은 지도에 경계가 없어, build_course가 그 사이로 경로를 낼 수 있다.
첫 바퀴 궤적을 따라 좌우로 가장 가까운 벽(점유 셀)까지의 거리를 재고, 경계가 min_gap 이상 비어 있는 구간은
양 끝 거리 사이를 호 길이에 따라 선형으로 바꿔 가며 차선 점을 만든다 (궤적 모양을 따라 휘어진다).
채운 점은 점유 격자(벽), 카메라 차선 레이어(lane_xy), 차선 셀(lane_cells)에 추가한다. LiDAR 레이어는 그대로.

  source ~/team_seven/install/setup.bash
  python3 ~/team_seven/scripts/maps/fill_lane_gaps.py                     # maps/track.map.zip 보정 (원본은 .raw.zip)
  python3 ~/team_seven/scripts/maps/fill_lane_gaps.py --dry-run           # 찾은 구간만 출력·그림 저장
  python3 ~/team_seven/scripts/maps/fill_lane_gaps.py --map maps/x.map.zip --min-gap 0.3 --max-gap 4.0

결과: 보정한 지도(같은 이름, meta.yaml에 lane_gap_fill 기록), 원본 백업 <이름>.raw.zip (이미 있으면 유지),
보정 지도 미리보기 <이름>.png, 채운 위치 확인용 <이름>.fill.png (자홍 = 채운 점).
보정 후 경로: ros2 run lap_planner build_course
"""
import argparse
import datetime
import os
import shutil
import sys

import numpy as np

from lap_planner.course_archive import load_map, save_course
from lap_planner.map_preview import map_png_for, save_map_png
from lap_planner.reference import close_loop, lap_from_graph, normals_closed, resample_closed, smooth_closed


def find_runs(missing, ds, min_gap):
    """닫힌 고리 위 True 연속 구간 → [(시작 idx, 끝 idx)] (끝이 처음과 이어지면 하나로)."""
    n = len(missing)
    if missing.all() or not missing.any():
        return []
    k = int(np.argmin(missing))                       # 경계가 있는 점에서 시작해 고리 이음매 문제를 없앤다
    order = (np.arange(n) + k) % n
    runs, i = [], 0
    while i < n:
        if missing[order[i]]:
            j = i
            while j + 1 < n and missing[order[j + 1]]:
                j += 1
            if (j - i + 1) * ds >= min_gap:
                runs.append((int(order[i]), int(order[j])))
            i = j + 1
        else:
            i += 1
    return runs


def main():
    ws = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ap = argparse.ArgumentParser(description='지도의 끊긴 차선 경계를 궤적을 따라 이어 채운다')
    ap.add_argument('--map', default=os.path.join(ws, 'maps', 'track.map.zip'))
    ap.add_argument('--min-gap', type=float, default=0.3, help='이보다 긴 빈 구간만 채움 [m]')
    ap.add_argument('--max-gap', type=float, default=4.0, help='이보다 긴 빈 구간은 건너뜀 (트랙 출입구일 수 있음) [m]')
    ap.add_argument('--search', type=float, default=1.6, help='궤적에서 경계를 찾는 최대 거리 [m]')
    ap.add_argument('--spacing', type=float, default=0.05, help='채우는 차선 점 간격 [m]')
    ap.add_argument('--clear-driven', type=float, default=0.0, metavar='R',
                    help='차 중심이 지나간 자리에서 R [m] 안의 벽 셀·LiDAR 점을 지운다 (출발할 때 옆에 서 있던 사람 등 '
                         '허상 제거, 차 반폭 0.15 권장). 0이면 안 함. 차선 잇기보다 먼저 한다')
    ap.add_argument('--out', help='저장할 지도 파일 (기본: --map 덮어쓰기, 이때 원본은 .raw.zip으로 백업)')
    ap.add_argument('--dry-run', action='store_true')
    args = ap.parse_args()

    map_file = os.path.abspath(os.path.expanduser(args.map))
    course, meta = load_map(map_file)
    g = course.grid
    W, H, res = g.info.width, g.info.height, g.info.resolution
    ox, oy = g.info.origin.position.x, g.info.origin.position.y
    cells = np.asarray(g.data, dtype=np.int16).reshape(H, W).copy()

    traj = np.array([(p.pose.position.x, p.pose.position.y) for p in course.reference.poses], dtype=float)
    cleared = 0
    if args.clear_driven > 0:
        from scipy.spatial import cKDTree
        dense = [traj[0]]
        for a, b in zip(traj[:-1], traj[1:]):
            n = max(1, int(np.ceil(np.hypot(*(b - a)) / 0.02)))
            dense += [a + (b - a) * t for t in (np.arange(1, n + 1) / n)]
        tree = cKDTree(np.array(dense))
        jj, ii = np.nonzero(cells >= 65)
        d, _ = tree.query(np.c_[ox + (ii + 0.5) * res, oy + (jj + 0.5) * res])
        kill = d < args.clear_driven
        cells[jj[kill], ii[kill]] = 0
        cleared = int(kill.sum())
        lid = np.asarray(course.lidar_xy, dtype=float).reshape(-1, 2)
        keep = tree.query(lid)[0] >= args.clear_driven if len(lid) else np.zeros(0, bool)
        removed_lidar = int((~keep).sum())
        course.lidar_xy = [float(v) for v in lid[keep].ravel()]
        print(f'지나간 자리 {args.clear_driven} m 안: 벽 셀 {cleared}개, LiDAR 점 {removed_lidar}개 지움')
    p0 = np.asarray(meta.get('start_xy') or traj[0], dtype=float)
    lap = lap_from_graph(traj, p0, float(meta.get('min_lap_length', 15.0)))
    if lap is None:
        print('실패: 궤적에서 닫힌 한 바퀴를 찾지 못했습니다')
        return 1
    ref = close_loop(lap, p0)
    ref, ds = resample_closed(ref, 0.1)
    ref = smooth_closed(ref, 0.6, ds)
    nrm = normals_closed(ref)                          # 왼쪽 법선

    def occupied(xy):
        i = int(np.floor((xy[0] - ox) / res))
        j = int(np.floor((xy[1] - oy) / res))
        return 0 <= i < W and 0 <= j < H and cells[j, i] >= 65

    def march(p, n):
        for d in np.arange(0.05, args.search, res / 2):
            if occupied(p + n * d):
                return d
        return np.nan

    def consistent(d, window=8, tol=0.20):
        """이웃(±window점)의 경계 거리 중앙값과 tol 넘게 다른 점은 잡음(트랙 안 작은 물체 등)으로 보고 비운다."""
        d = d.copy()
        n = len(d)
        for _ in range(2):
            out = d.copy()
            for i in range(n):
                if not np.isfinite(d[i]):
                    continue
                nb = d[[(i + k) % n for k in range(-window, window + 1) if k != 0]]
                nb = nb[np.isfinite(nb)]
                if len(nb) >= 3 and abs(d[i] - np.median(nb)) > tol:
                    out[i] = np.nan
            d = out
        return d

    raw_dist = {'left': np.array([march(p, n) for p, n in zip(ref, nrm)]),
                'right': np.array([march(p, -n) for p, n in zip(ref, nrm)])}
    dist = {k: consistent(v) for k, v in raw_dist.items()}
    sign = {'left': 1.0, 'right': -1.0}
    n_pts = len(ref)
    added, report = [], []
    max_extend = int(round(1.0 / ds))                  # 끝 근처 잡음 때문에 구간을 늘리는 최대 길이 (1 m)
    for side, d in dist.items():
        raw = raw_dist[side]
        for a, b in find_runs(~np.isfinite(raw), ds, args.min_gap):   # 경계가 실제로 없는 곳만
            # 끝 바로 바깥이 잡음(이웃과 동떨어진 경계)이면 잡음 너머 진짜 경계까지 구간을 늘린다
            for _ in range(max_extend):
                if np.isfinite(raw[(a - 1) % n_pts]) and not np.isfinite(d[(a - 1) % n_pts]):
                    a = (a - 1) % n_pts
                else:
                    break
            for _ in range(max_extend):
                if np.isfinite(raw[(b + 1) % n_pts]) and not np.isfinite(d[(b + 1) % n_pts]):
                    b = (b + 1) % n_pts
                else:
                    break
            length = (((b - a) % n_pts) + 1) * ds
            if length > args.max_gap:
                report.append(f'  {side} {a}~{b} ({length:.1f} m): max_gap보다 길어 건너뜀')
                continue

            def end_offset(start, step):                # 빈 구간 바로 바깥 3점의 경계 거리 중앙값
                vals = [d[(start + step * k) % n_pts] for k in range(1, 6)]
                vals = [v for v in vals if np.isfinite(v)][:3]
                return float(np.median(vals)) if vals else np.nan
            d0, d1 = end_offset(a, -1), end_offset(b, +1)
            if not (np.isfinite(d0) and np.isfinite(d1)):
                report.append(f'  {side} {a}~{b}: 양 끝 경계를 못 찾아 건너뜀')
                continue
            idx = [(a - 1 + k) % n_pts for k in range(((b - a) % n_pts) + 3)]   # 양 끝 한 점씩 겹쳐 이음
            span = len(idx) - 1
            pts = []
            for k in range(span):
                i0, i1 = idx[k], idx[k + 1]
                steps = max(1, int(np.ceil(np.hypot(*(ref[i1] - ref[i0])) / args.spacing)))
                for t in np.arange(steps) / steps:
                    u = (k + t) / span
                    off = (1 - u) * d0 + u * d1
                    p = (1 - t) * ref[i0] + t * ref[i1]
                    nv = (1 - t) * nrm[i0] + t * nrm[i1]
                    nv /= np.linalg.norm(nv)
                    pts.append(p + sign[side] * off * nv)
            added.append(np.array(pts))
            report.append(f'  {side} {a}~{b} ({length:.1f} m): 경계 거리 {d0:.2f} → {d1:.2f} m, 점 {len(pts)}개')

    print(f'지도: {map_file}')
    print(f'첫 바퀴 {len(ref)}점 ({len(ref) * ds:.1f} m), 경계 찾음 왼쪽 {np.isfinite(dist["left"]).sum()} / '
          f'오른쪽 {np.isfinite(dist["right"]).sum()} (잡음으로 뺀 점 왼쪽 '
          f'{np.isfinite(raw_dist["left"]).sum() - np.isfinite(dist["left"]).sum()}, 오른쪽 '
          f'{np.isfinite(raw_dist["right"]).sum() - np.isfinite(dist["right"]).sum()})')
    print('\n'.join(report) if report else '  끊긴 구간 없음')
    if not added and not cleared:
        return 0
    fill = np.vstack(added) if added else np.zeros((0, 2))
    out_file = os.path.abspath(os.path.expanduser(args.out)) if args.out else map_file

    import cv2
    stem = os.path.splitext(out_file)[0]
    for x, y in fill:                                  # 점유 격자에 벽으로 (테이프 폭 정도로 한 셀)
        i, j = int(np.floor((x - ox) / res)), int(np.floor((y - oy) / res))
        if 0 <= i < W and 0 <= j < H:
            cells[j, i] = 100
    if args.dry_run:
        print('--dry-run: 저장하지 않음')
    else:
        raw = os.path.splitext(map_file)[0] + '.raw.zip' if out_file == map_file else map_file
        if out_file == map_file:                     # 입력을 덮어쓸 때만 원본 백업
            if not os.path.exists(raw):
                shutil.copy2(map_file, raw)
                print(f'원본 백업: {raw}')
            else:
                print(f'원본 백업 유지: {raw} (이미 있음)')
        course.grid.data = cells.astype(np.int8).ravel().tolist()
        course.lane_xy = list(course.lane_xy) + [float(v) for v in fill.ravel()]
        from geometry_msgs.msg import Point
        for x, y in fill:
            pt = Point()
            pt.x = (np.floor((x - ox) / res) + 0.5) * res + ox
            pt.y = (np.floor((y - oy) / res) + 0.5) * res + oy
            pt.z = 0.01
            course.lane_cells.cells.append(pt)
        new_meta = dict(meta)
        new_meta['lane_gap_fill'] = {
            'at': datetime.datetime.now().isoformat(timespec='seconds'),
            'segments': report, 'points': int(len(fill)), 'raw_backup': os.path.basename(raw),
            'clear_driven_m': float(args.clear_driven), 'cleared_wall_cells': cleared}
        save_course(out_file, course, meta=new_meta)
        save_map_png(map_png_for(out_file), course, p0, 'edited: scripts/maps/fill_lane_gaps.py')
        print(f'보정 지도 저장: {out_file}\n미리보기: {map_png_for(out_file)}')

    # 채운 위치 확인 그림: 원래 지도 + 채운 점(자홍)
    img = np.full((H, W, 3), 205, np.uint8)
    img[cells == 0] = 255
    img[cells >= 65] = 0
    img = np.ascontiguousarray(img[::-1])
    sc = max(1, int(round(800 / max(W, H))))
    img = cv2.resize(img, (W * sc, H * sc), interpolation=cv2.INTER_NEAREST)

    def px(p):
        return int((p[0] - ox) / res * sc), int((H - 1 - (p[1] - oy) / res) * sc)
    for p in np.asarray(course.lane_xy).reshape(-1, 2):
        cv2.circle(img, px(p), 1, (0, 200, 255), -1)
    for p in fill:
        cv2.circle(img, px(p), 2, (255, 0, 255), -1)
    cv2.polylines(img, [np.array([px(p) for p in ref], np.int32).reshape(-1, 1, 2)], True, (230, 160, 0), 1)
    cv2.putText(img, 'magenta = filled lane, yellow = camera lane, blue = first lap', (6, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
    cv2.imwrite(stem + '.fill.png', img)
    print(f'채운 위치: {stem}.fill.png')
    return 0


if __name__ == '__main__':
    sys.exit(main())
