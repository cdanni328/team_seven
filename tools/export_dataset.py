#!/usr/bin/env python3
"""rosbag2 또는 동영상(mp4/mov/avi/mkv) -> 카메라 프레임(jpg) 추출.

ROS 없이도 동작 (pip install rosbags opencv-python numpy).

사용 예:
    python3 export_dataset.py ~/rosbags/manual_camera_*/bag --out ~/lane_data/frames --fps 3
    python3 export_dataset.py ~/videos/*.mp4 --out ~/lane_data/frames --fps 3

결과:
    <out>/<세션이름>/<세션이름>_000123.jpg
    세션이름 = bag 폴더의 상위 폴더 이름 (예: manual_camera_20261203_1530), 동영상이면 파일 이름
    -> 나중에 학습/검증을 '세션 단위'로 나눌 때 이 폴더 이름을 씀.
"""
import argparse
from pathlib import Path

import cv2
import numpy as np
from rosbags.highlevel import AnyReader
from rosbags.typesys import Stores, get_typestore


def image_to_bgr(msg):
    """sensor_msgs/Image -> BGR numpy. FLIR(Spinnaker)는 bayer로 나올 수 있어 같이 처리."""
    enc = msg.encoding.lower()
    h, w, step = msg.height, msg.width, msg.step
    buf = np.frombuffer(bytes(msg.data), dtype=np.uint8)
    if enc in ('bgr8', 'rgb8'):
        img = buf.reshape(h, step)[:, : w * 3].reshape(h, w, 3)
        return img if enc == 'bgr8' else cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if enc in ('bgra8', 'rgba8'):
        img = buf.reshape(h, step)[:, : w * 4].reshape(h, w, 4)
        return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR if enc == 'bgra8' else cv2.COLOR_RGBA2BGR)
    if enc in ('mono8', '8uc1'):
        return cv2.cvtColor(buf.reshape(h, step)[:, :w], cv2.COLOR_GRAY2BGR)
    bayer = {
        # OpenCV 이름 규칙이 ROS와 다름 (cv_bridge와 같은 대응)
        'bayer_rggb8': cv2.COLOR_BayerBG2BGR,
        'bayer_bggr8': cv2.COLOR_BayerRG2BGR,
        'bayer_gbrg8': cv2.COLOR_BayerGR2BGR,
        'bayer_grbg8': cv2.COLOR_BayerGB2BGR,
    }
    if enc in bayer:
        return cv2.cvtColor(buf.reshape(h, step)[:, :w], bayer[enc])
    raise ValueError(f'지원하지 않는 encoding: {msg.encoding}')


VIDEO_EXT = {'.mp4', '.mov', '.avi', '.mkv', '.m4v'}


def export_video(path: Path, out_root: Path, fps: float, quality: int) -> int:
    name = path.stem
    out_dir = out_root / name
    out_dir.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(str(path))
    if not cap.isOpened():
        print(f'[건너뜀] {path}: 열 수 없음')
        return 0
    period = 1.0 / fps
    next_t, n = 0.0, 0
    while True:
        ok, img = cap.read()
        if not ok:
            break
        t = cap.get(cv2.CAP_PROP_POS_MSEC) / 1000.0
        if t + 1e-6 < next_t:
            continue
        next_t = t + period
        cv2.imwrite(str(out_dir / f'{name}_{n:06d}.jpg'), img, [cv2.IMWRITE_JPEG_QUALITY, quality])
        n += 1
    cap.release()
    print(f'{name}: {n}장 -> {out_dir}')
    return n


def session_name(bag_path: Path) -> str:
    # ~/rosbags/manual_camera_<시간>/bag  ->  manual_camera_<시간>
    return bag_path.parent.name if bag_path.name == 'bag' else bag_path.name


def export_bag(bag_path: Path, out_root: Path, topic: str, fps: float, quality: int) -> int:
    name = session_name(bag_path)
    out_dir = out_root / name
    out_dir.mkdir(parents=True, exist_ok=True)
    typestore = get_typestore(Stores.ROS2_HUMBLE)
    period_ns = int(1e9 / fps)
    next_t = None
    n = 0
    with AnyReader([bag_path], default_typestore=typestore) as reader:
        conns = [c for c in reader.connections if c.topic == topic]
        if not conns:
            topics = sorted({c.topic for c in reader.connections})
            print(f'[건너뜀] {bag_path}: {topic} 없음. 있는 토픽: {topics}')
            return 0
        for conn, t_ns, raw in reader.messages(connections=conns):
            if next_t is not None and t_ns < next_t:
                continue
            next_t = t_ns + period_ns
            img = image_to_bgr(reader.deserialize(raw, conn.msgtype))
            cv2.imwrite(str(out_dir / f'{name}_{n:06d}.jpg'), img,
                        [cv2.IMWRITE_JPEG_QUALITY, quality])
            n += 1
    print(f'{name}: {n}장 -> {out_dir}')
    return n


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('bags', nargs='+', type=Path, help='bag 폴더(metadata.yaml 있는 곳) 또는 동영상 파일')
    ap.add_argument('--out', type=Path, required=True)
    ap.add_argument('--topic', default='/camera/image_raw')
    ap.add_argument('--fps', type=float, default=3.0, help='초당 몇 장 뽑을지 (2~5 권장)')
    ap.add_argument('--quality', type=int, default=95)
    args = ap.parse_args()
    # 윈도우 PowerShell/cmd는 *.mp4를 펼쳐주지 않으므로 직접 펼침. 폴더를 주면 안의 동영상 전부.
    paths = []
    for b in args.bags:
        b = b.expanduser()
        if any(ch in str(b) for ch in '*?['):
            paths += sorted(Path(b.anchor or '.').glob(str(b.relative_to(b.anchor)) if b.anchor else str(b)))
        elif b.is_dir() and not (b / 'metadata.yaml').exists():
            paths += sorted(p for p in b.iterdir() if p.suffix.lower() in VIDEO_EXT)
        else:
            paths.append(b)
    if not paths:
        raise SystemExit('입력 파일을 못 찾음')
    total = 0
    for b in paths:
        b, out = b.expanduser(), args.out.expanduser()
        if b.suffix.lower() in VIDEO_EXT:
            total += export_video(b, out, args.fps, args.quality)
        else:
            total += export_bag(b, out, args.topic, args.fps, args.quality)
    print(f'총 {total}장')


if __name__ == '__main__':
    main()
