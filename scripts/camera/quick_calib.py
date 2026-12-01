"""카메라 내부 파라미터 계산 (camera_calibration 의 SAVE 결과 /tmp/calibrationdata.tar.gz 를 푼 폴더 사용).

가벼운 내부 파라미터 계산 (plumb_bob k1,k2,p1,p2,k3).
usage: quick_calib.py <out_dir> <img_dir> [<img_dir> ...]
- 코너 검출 결과를 <out_dir>/corners.npz 에 캐시 (다음 실행은 검출 생략)
- 보드가 0.3 m보다 가까운 장면(초점 흐림)과 오차 큰 장면 제거
- 화면 위치/거리/기울기가 겹치지 않게 최대 MAX_VIEWS장만 골라 계산
- 출력: 사진이 전체 센서(1920x1200)면 ost_full.yaml + ost_crop.yaml (1280x720, offset 320,240),
  차량 설정 그대로(1280x720 crop) 찍은 사진이면 ost_crop.yaml 하나
  P는 alpha=1(잘림 없음, 검은 테두리), 정사각 픽셀, 주점은 영상 중앙
"""
import glob
import os
import sys

import cv2
import numpy as np

COLS, ROWS, SQ = 10, 7, 0.025
W, H = 1920, 1200   # 사진에서 다시 읽는다
FULL = (1920, 1200)
CROP = (320, 240, 1280, 720)   # offset_x, offset_y, width, height (flir_camera.yaml)
MAX_VIEWS = 40
out_dir, dirs = sys.argv[1], sys.argv[2:]
obj = np.zeros((COLS * ROWS, 3), np.float32)
obj[:, :2] = np.mgrid[0:COLS, 0:ROWS].T.reshape(-1, 2) * SQ

cache = os.path.join(out_dir, 'corners.npz')
if os.path.exists(cache):
    d = np.load(cache, allow_pickle=True)
    names, corners = list(d['names']), list(d['corners'])
    print(f'cache: {len(corners)} views')
    H, W = cv2.imread(str(names[0]), 0).shape
else:
    names, corners = [], []
    fs = [f for dd in dirs for f in sorted(glob.glob(dd + '/left-*.png'))]
    H, W = cv2.imread(fs[0], 0).shape
    for i, f in enumerate(fs):
        g = cv2.imread(f, 0)
        small = cv2.resize(g, (W // 2, H // 2))           # 절반 크기로 빠르게 찾고
        ok, c = cv2.findChessboardCorners(small, (COLS, ROWS),
                                          cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK)
        if ok:
            c = c * 2.0
        else:                                             # 작게 찍힌 보드는 원본 해상도로 다시
            ok, c = cv2.findChessboardCorners(g, (COLS, ROWS),
                                              cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:                                            # 원본에서 subpixel 보정
            c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1), (3, 30, 1e-3))
            names.append(f)
            corners.append(c)
        print(f'\rdetect {i + 1}/{len(fs)} ok {len(corners)}', end='', flush=True)
    print()
    np.savez(cache, names=np.array(names), corners=np.array(corners))


def calib(ip, flags=0):
    rms, K, D, rv, tv = cv2.calibrateCamera([obj] * len(ip), ip, (W, H), None, None, flags=flags,
                                            criteria=(3, 60, 1e-7))
    err = []
    for c, r, t in zip(ip, rv, tv):
        p, _ = cv2.projectPoints(obj, r, t, K, D)
        err.append(np.sqrt(np.mean(np.sum((p - c) ** 2, axis=2))))
    return rms, K, D, rv, tv, np.array(err)


def pick(idx, ip, tv, rv, n):
    """보드 중심 위치(3x3 칸) x 거리(가까움/멂) x 기울기 구간에 고르게 분배해서 n장 고른다."""
    keys = {}
    for i in idx:
        cx, cy = ip[i].reshape(-1, 2).mean(0)
        R, _ = cv2.Rodrigues(rv[i])
        tilt = np.degrees(np.arccos(abs(R[2, 2])))
        k = (int(cx / W * 3), int(cy / H * 3), int(tv[i][2, 0] > 0.6), int(tilt > 25))
        keys.setdefault(k, []).append(i)
    out = []
    while len(out) < n and any(keys.values()):
        for k in list(keys):
            if keys[k] and len(out) < n:
                out.append(keys[k].pop(0))
    return out


ip = [c.astype(np.float32) for c in corners]
# 1차: 거리·자세 추정용 (빠르게, 일부만)
sub = list(range(0, len(ip), max(1, len(ip) // 30)))
_, K0, D0, _, _, _ = calib([ip[i] for i in sub])
rv, tv = [], []
for c in ip:
    _, r, t = cv2.solvePnP(obj, c, K0, D0)
    rv.append(r)
    tv.append(t)
near = [i for i in range(len(ip)) if tv[i][2, 0] < 0.3]
cand = [i for i in range(len(ip)) if i not in near]
sel = pick(cand, ip, tv, rv, MAX_VIEWS)
print(f'{len(ip)} views, dropped {len(near)} closer than 0.3 m, using {len(sel)}')
for it in range(2):
    rms, K, D, _, _, err = calib([ip[i] for i in sel])
    thr = max(2.5 * np.median(err), 0.4)
    bad = [s for s, e in zip(sel, err) if e > thr]
    if not bad:
        break
    print(f'  drop {len(bad)} views > {thr:.2f}px')
    sel = [s for s in sel if s not in bad]
rms, K, D, _, _, err = calib([ip[i] for i in sel])
D = D.ravel()[:5]

allc = np.vstack([ip[i].reshape(-1, 2) for i in sel])
rmax = np.hypot(W / 2, H / 2)
r = np.hypot(allc[:, 0] - W / 2, allc[:, 1] - H / 2) / rmax
occ = np.zeros((4, 6), int)
np.add.at(occ, (np.clip((allc[:, 1] / H * 4).astype(int), 0, 3), np.clip((allc[:, 0] / W * 6).astype(int), 0, 5)), 1)
k1, k2, _, _, k3 = D
rr = np.linspace(0, 3, 3001)
rd = rr * (1 + k1 * rr**2 + k2 * rr**4 + k3 * rr**6)
dec = np.diff(rd) <= 0
rd_max = rd[np.argmax(dec)] if dec.any() else rd[-1]


def corner_r(w, h, cx, cy):
    return max(np.hypot((x - cx) / K[0, 0], (y - cy) / K[1, 1]) for x in (0, w - 1) for y in (0, h - 1))


print(f'\nRMS {rms:.3f}px on {len(sel)} views (per-view median {np.median(err):.2f}, max {err.max():.2f})')
print(f'fx {K[0, 0]:.2f} fy {K[1, 1]:.2f} cx {K[0, 2]:.2f} cy {K[1, 2]:.2f}')
print('D', np.round(D, 6))
print(f'coverage: max {100 * r.max():.0f}% of corner radius, {(r > 0.8).sum()} pts beyond 80%')
print('6x4 cell counts:\n', occ)


def write(path, w, h, Kc):
    cr = corner_r(w, h, Kc[0, 2], Kc[1, 2])
    valid = rd_max > cr * 1.02
    if valid:
        P1, _ = cv2.getOptimalNewCameraMatrix(Kc, D, (w, h), 1.0, (w, h), centerPrincipalPoint=True)
        f = min(P1[0, 0], P1[1, 1])
    else:                       # 모서리에서 모델이 꺾임: alpha=1 계산이 발산하므로 유효 반경까지만 펼친다
        f = None
    if f is None or f < 0.3 * Kc[0, 0]:
        # 영상 가장자리 중 모델이 유효한 점들만으로 확대율 결정
        b = np.array([[x, y] for x in np.linspace(0, w - 1, 41) for y in (0, h - 1)] +
                     [[x, y] for y in np.linspace(0, h - 1, 41) for x in (0, w - 1)], np.float64)
        rn = np.hypot((b[:, 0] - Kc[0, 2]) / Kc[0, 0], (b[:, 1] - Kc[1, 2]) / Kc[1, 1])
        b = b[rn < rd_max * 0.98]
        u = cv2.undistortPoints(b.reshape(-1, 1, 2), Kc, D).reshape(-1, 2)
        f = min((w / 2) / np.abs(u[:, 0]).max(), (h / 2) / np.abs(u[:, 1]).max())
    P = np.array([[f, 0, (w - 1) / 2, 0], [0, f, (h - 1) / 2, 0], [0, 0, 1, 0]])
    fmt = lambda a: ', '.join(f'{v:.6f}' for v in np.ravel(a))  # noqa: E731
    with open(path, 'w') as fo:
        fo.write(f"""image_width: {w}
image_height: {h}
camera_name: flir_camera
camera_matrix:
  rows: 3
  cols: 3
  data: [{fmt(Kc)}]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [{fmt(D)}]
rectification_matrix:
  rows: 3
  cols: 3
  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix:
  rows: 3
  cols: 4
  data: [{fmt(P)}]
# quick_calib.py: RMS {rms:.3f}px, {len(sel)} views, alpha=1 (no crop), square pixels
# corner model valid: {valid} (model ok to r_d {rd_max:.3f}, image corner needs {cr:.3f})
""")
    print(f'wrote {path}: P f={f:.1f}, corner model valid={valid}')


if (W, H) == FULL:
    write(os.path.join(out_dir, 'ost_full.yaml'), W, H, K)
    Kc = K.copy()
    Kc[0, 2] -= CROP[0]
    Kc[1, 2] -= CROP[1]
    write(os.path.join(out_dir, 'ost_crop.yaml'), CROP[2], CROP[3], Kc)
else:
    write(os.path.join(out_dir, 'ost_crop.yaml'), W, H, K)
