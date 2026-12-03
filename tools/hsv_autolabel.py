#!/usr/bin/env python3
"""HSV 노란색 마스크 -> YOLO-seg polygon 라벨 자동 생성 + 학습/검증 세션 분리.

입력: export_dataset.py 결과 폴더 (<frames>/<세션이름>/*.jpg)
출력 (YOLO 형식, 코랩에 그대로 올리면 됨):
    <out>/images/{train,val}/xxx.jpg   <- 'ROI 부분만' 잘라낸 이미지 (lane_perception이 YOLO에 주는 것과 같게)
    <out>/labels/{train,val}/xxx.txt   <- "0 x1 y1 x2 y2 ..." (0~1 정규화), 테이프 없으면 빈 파일
    <out>/check/xxx.jpg                <- 확인용 겹쳐 그린 그림 (빨강=라벨). 틀린 것만 골라 고치기
    <out>/data.yaml

사용 예:
    python3 hsv_autolabel.py ~/lane_data/frames --out ~/lane_data/yolo \
        --val-sessions manual_camera_20261203_1600

!! 주의: 아래 HSV/ROI 값은 인수인계 노트(config/lane_perception.yaml) 기준.
   팀 코드 masks.py의 HSV 마스크에 모폴로지 등 추가 처리가 있으면 make_mask()를 거기에 맞추기.
"""
import argparse
import shutil
from pathlib import Path

import cv2
import numpy as np

# config/lane_perception.yaml 값 (노트 기준)
HSV_LO = (12, 95, 55)
HSV_HI = (35, 255, 255)
PROCESS_WIDTH = 640
ROI_TOP_RATIO = 0.37


def to_roi(bgr):
    """lane_perception과 같은 방식으로: 폭 640으로 줄이고, 위쪽 37%를 잘라냄."""
    h, w = bgr.shape[:2]
    if w != PROCESS_WIDTH:
        bgr = cv2.resize(bgr, (PROCESS_WIDTH, round(h * PROCESS_WIDTH / w)), interpolation=cv2.INTER_AREA)
    top = int(bgr.shape[0] * ROI_TOP_RATIO)
    return bgr[top:]


def make_mask(roi_bgr):
    hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, HSV_LO, HSV_HI)
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)   # 작은 점 노이즈 제거
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)  # 테이프 끊긴 곳 메우기
    return mask


def add_faded_tape(mask, roi_bgr, min_area=40, min_aspect=5.0, max_v=200):
    """빛 받아 옅어진/먼 테이프 보충 (12/3, v1 모델이 이 부분을 놓쳐서 추가).
    완화 범위(H 26~40, S>=60, V>=110)로 잡은 덩어리 중 '가늘고 긴 것'만 기존 마스크에 더함.
    H>=26이라 햇빛 바닥(H 21~25)은 안 들어오고, 길쭉한 것만 받아 점 잡음도 버림.
    평균 V>max_v인 덩어리도 버림: 햇빛 드는 밝은 바닥 V 204~253 / 옅은 테이프 V 118~193 (165001 확인)."""
    hsv = cv2.cvtColor(roi_bgr, cv2.COLOR_BGR2HSV)
    relaxed = cv2.inRange(hsv, (26, 60, 110), (40, 255, 255))
    n, lab, st, _ = cv2.connectedComponentsWithStats(relaxed, connectivity=8)
    out = mask.copy()
    for i in range(1, n):
        if st[i, cv2.CC_STAT_AREA] < min_area:
            continue
        pts = np.column_stack(np.nonzero(lab == i)).astype(np.float32)
        (_, _), (w, h), _ = cv2.minAreaRect(pts)
        if max(w, h) / max(min(w, h), 1.0) < min_aspect:
            continue
        if hsv[..., 2][lab == i].mean() > max_v:
            continue
        out[lab == i] = 255
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    return cv2.morphologyEx(out, cv2.MORPH_CLOSE, k)  # 기존 테이프와 이어 붙이기


def mask_to_polygons(mask, min_area, eps_px, hsv=None, min_hue=0, min_sat=0):
    h, w = mask.shape
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    polys = []
    for c in contours:
        if cv2.contourArea(c) < min_area:
            continue
        if hsv is not None:
            # 덩어리 평균 색으로 거르기 (12/3 실제 영상 확인 결과):
            #   차선 테이프 H 19~29 S 140~200 / 빛 받아 옅어진 테이프 H 29~32 S 108~124 (살려야 함)
            #   주황 표지판 H 12~18, 화면 위 끝에 붙어 있음 / 햇빛 받은 바닥 H 21~25 S 99~112
            blob = np.zeros_like(mask)
            cv2.drawContours(blob, [c], -1, 255, -1)
            mean_h, mean_s = cv2.mean(hsv, blob)[:2]
            touches_top = cv2.boundingRect(c)[1] == 0
            if mean_h < min_hue or (touches_top and mean_h < min_hue + 2):
                continue  # 주황색 물체
            if mean_s < min_sat and mean_h < 27:
                continue  # 햇빛 받은 누런 바닥 (옅은 테이프는 H가 높아서 남음)
        c = cv2.approxPolyDP(c, eps_px, True).reshape(-1, 2)
        if len(c) < 3:
            continue
        polys.append(c.astype(np.float32) / [w, h])
    return polys


def draw_check(roi, polys):
    vis = roi.copy()
    h, w = roi.shape[:2]
    for p in polys:
        pts = (p * [w, h]).astype(np.int32)
        overlay = vis.copy()
        cv2.fillPoly(overlay, [pts], (0, 0, 255))
        vis = cv2.addWeighted(overlay, 0.4, vis, 0.6, 0)
        cv2.polylines(vis, [pts], True, (0, 0, 255), 1)
    return np.hstack([roi, vis])  # 왼쪽 원본, 오른쪽 라벨


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('frames', type=Path)
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--val-sessions', nargs='*', default=[],
                    help='검증용으로 뺄 세션 폴더 이름들. 비우면 마지막 세션 하나를 검증용으로 씀')
    ap.add_argument('--min-area', type=float, default=150, help='이보다 작은 노란 덩어리는 무시 (px²)')
    ap.add_argument('--min-hue', type=float, default=18, help='덩어리 평균 H가 이보다 작으면 버림 (주황색 물체)')
    ap.add_argument('--min-sat', type=float, default=125, help='덩어리 평균 S가 이보다 작으면 버림 (햇빛 받은 바닥)')
    ap.add_argument('--no-faded', action='store_true', help='옅어진 테이프 보충(add_faded_tape) 끄기')
    ap.add_argument('--eps', type=float, default=1.5, help='polygon 단순화 정도 (px)')
    args = ap.parse_args()

    frames, out = args.frames.expanduser(), args.out.expanduser()
    sessions = sorted(d for d in frames.iterdir() if d.is_dir())
    if not sessions:
        raise SystemExit(f'{frames} 아래에 세션 폴더가 없음')
    val = set(args.val_sessions) or {sessions[-1].name}
    unknown = val - {s.name for s in sessions}
    if unknown:
        raise SystemExit(f'없는 세션 이름: {unknown}')
    if len(val) == len(sessions):
        print('[경고] 모든 세션이 검증용 -> 학습 데이터 없음')

    if out.exists():
        shutil.rmtree(out)
    for sub in ('images/train', 'images/val', 'labels/train', 'labels/val', 'check'):
        (out / sub).mkdir(parents=True)

    stats = {'train': [0, 0], 'val': [0, 0]}  # [전체, 테이프 없음]
    for s in sessions:
        split = 'val' if s.name in val else 'train'
        for img_path in sorted(s.glob('*.jpg')):
            roi = to_roi(cv2.imread(str(img_path)))
            hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
            mask = make_mask(roi)
            if not args.no_faded:
                mask = add_faded_tape(mask, roi)
            polys = mask_to_polygons(mask, args.min_area, args.eps, hsv, args.min_hue, args.min_sat)
            cv2.imwrite(str(out / 'images' / split / img_path.name), roi)
            with open(out / 'labels' / split / (img_path.stem + '.txt'), 'w') as f:
                for p in polys:
                    f.write('0 ' + ' '.join(f'{v:.5f}' for v in p.ravel()) + '\n')
            cv2.imwrite(str(out / 'check' / img_path.name), draw_check(roi, polys))
            stats[split][0] += 1
            stats[split][1] += not polys

    (out / 'data.yaml').write_text(
        f'path: {out}\ntrain: images/train\nval: images/val\nnames:\n  0: lane\n')
    for k, (n, empty) in stats.items():
        print(f'{k}: {n}장 (테이프 못 찾음 {empty}장)')
    print(f'검증 세션: {sorted(val)}')
    print(f'확인용 그림: {out / "check"}  ← 훑어보고 틀린 라벨 찾기')


if __name__ == '__main__':
    main()
