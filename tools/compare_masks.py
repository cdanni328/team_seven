#!/usr/bin/env python3
"""HSV vs YOLO 마스크 비교 (구현명세서 6.2 검증, 인수인계 노트 3장 6단계).

같은 프레임을 lane_perception과 똑같은 순서(폭 640 축소 -> ROI -> 마스크 -> 왜곡 보정 -> BEV -> LaneDetector)로
처리해서, 마스크 방법별로 차선 검출 성공률·좌우 간격·처리 시간을 비교한다. ROS 없이 동작.

입력: export_dataset.py 결과 폴더 (<frames>/<세션이름>/*.jpg, 원본 1280x720 카메라 프레임)
사용 예 (노트북, onnx로):
    PYTHONPATH=<onnxruntime 있는 곳>:src/camera_perception/lane_perception \
    python3 tools/compare_masks.py ~/lane_data/frames --yolo ~/lane_data/lane_v2.onnx
"""
import argparse
import time
from pathlib import Path

import cv2
import numpy as np
import yaml

from lane_perception.geometry import load_camera_info_yaml, load_homography, pixels_to_ground, undistorter_from_info
from lane_perception.lanes import LaneDetector, LaneParams
from lane_perception.masks import make_backend

ROOT = Path(__file__).resolve().parent.parent
LP_DIR = ROOT / 'src/camera_perception/lane_perception'


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('frames', type=Path)
    ap.add_argument('--yolo', required=True, help='.onnx(노트북) 또는 .engine(젯슨)')
    ap.add_argument('--camera-info', type=Path, default=ROOT / 'src/f1tenth_system/course_bringup/config/camera_info.yaml')
    ap.add_argument('--fps', type=float, default=3.0, help='프레임 간격 (LaneDetector 직전 프레임 기억용)')
    ap.add_argument('--save', type=Path, help='HSV|YOLO 결과 그림을 저장할 폴더 (한쪽만 성공한 장면만)')
    args = ap.parse_args()

    cfg = yaml.safe_load(open(LP_DIR / 'config/lane_perception.yaml'))['lane_perception']['ros__parameters']
    hsv = {k: cfg[k] for k in ('h_min', 'h_max', 's_min', 's_max', 'v_min', 'v_max')}
    backends = {'hsv': make_backend('hsv', **hsv),
                'yolo': make_backend('yolo', yolo={'model': args.yolo, 'conf': cfg.get('yolo_conf', 0.25),
                                                   'iou': cfg.get('yolo_iou', 0.5), 'imgsz': cfg.get('yolo_imgsz', 480)})}
    pw, stride = int(cfg['process_width']), int(cfg['pixel_stride'])
    hom = load_homography(LP_DIR / cfg['homography_file'])
    und = undistorter_from_info(load_camera_info_yaml(args.camera_info), pw)
    lp = LaneParams(**{k: cfg[k] for k in ('x_min', 'x_max', 'y_max', 'min_blob_points', 'min_elongation',
                                           'lane_width', 'x_start', 'ds')})
    if args.save:
        args.save.mkdir(parents=True, exist_ok=True)

    stats = {n: {'both': 0, 'one': 0, 'none': 0, 'width': [], 'ms': []} for n in backends}
    total = 0
    for sess in sorted(d for d in args.frames.expanduser().iterdir() if d.is_dir()):
        dets = {n: LaneDetector(lp) for n in backends}          # 세션마다 기억 초기화
        for i, f in enumerate(sorted(sess.glob('*.jpg'))):
            img = cv2.imread(str(f))
            h, w = img.shape[:2]
            img = cv2.resize(img, (pw, round(h * pw / w)), interpolation=cv2.INTER_AREA)
            top = int(img.shape[0] * cfg['roi_top_ratio'])
            now = i / args.fps
            res = {}
            for n, be in backends.items():
                t = time.perf_counter()
                mask = be(img[top:])
                stats[n]['ms'].append((time.perf_counter() - t) * 1000)
                rows, cols = np.nonzero(mask[::stride, ::stride])
                uv = und.lut[rows * stride + top, cols * stride]
                g, ok = pixels_to_ground(hom, uv)
                r = dets[n].process(g[ok], now)
                res[n] = r
                nl = (r.left is not None) + (r.right is not None)
                k = ('none', 'one', 'both')[nl]
                stats[n][k] += 1
                if nl == 2:
                    stats[n]['width'].append(float(r.left.y(1.0) - r.right.y(1.0)))
            total += 1
            found = {n: r.left is not None or r.right is not None for n, r in res.items()}
            if args.save and found['hsv'] != found['yolo']:
                vis = []
                for n in backends:
                    v = img.copy()
                    v[top:][backends[n](img[top:]) > 0] = (255, 0, 255)
                    r = res[n]
                    cv2.putText(v, f"{n} L:{'O' if r.left is not None else 'X'} R:{'O' if r.right is not None else 'X'}", (5, 25), 0, 0.8, (0, 255, 255), 2)
                    vis.append(v)
                cv2.imwrite(str(args.save / f.name), np.hstack(vis))

    print(f'프레임 {total}장 (차선 폭 설정 {lp.lane_width} m)')
    print(f"{'':6}{'양쪽 검출':>10}{'한쪽만':>8}{'못 찾음':>8}{'간격 평균±표준편차 [m]':>24}{'마스크 ms':>10}")
    for n, s in stats.items():
        wd = np.array(s['width'])
        ws = f'{wd.mean():.2f}±{wd.std():.2f}' if len(wd) else '-'
        print(f"{n:6}{s['both'] / total:>10.1%}{s['one'] / total:>8.1%}{s['none'] / total:>8.1%}{ws:>24}{np.mean(s['ms']):>10.1f}")


if __name__ == '__main__':
    main()
