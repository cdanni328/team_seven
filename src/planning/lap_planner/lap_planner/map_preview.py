"""지도·코스 미리보기 PNG (ROS 노드 없이). 지도 저장(lap_planner_node)과 build_course가 같이 쓴다.

- 지도 미리보기 (<코스>.map.png): 점유 격자, 카메라 차선 점(노랑), 주행 궤적(하늘색), 출발점(초록)
- 코스 미리보기 (<코스>.png): 점유 격자 + 최적 경로를 목표 속도로 색칠(파랑 느림 → 빨강 빠름) + 출발점
"""
import os
import tempfile

import numpy as np


def _base(grid_msg, max_px=800):
    import cv2
    info = grid_msg.info
    w, h, res = info.width, info.height, info.resolution
    ox, oy = info.origin.position.x, info.origin.position.y
    cells = np.asarray(grid_msg.data, dtype=np.int16).reshape(h, w)
    img = np.full((h, w, 3), 205, np.uint8)                   # 미확인 = 회색
    img[cells == 0] = 255                                      # 빈 공간 = 흰색
    img[cells >= 65] = 0                                       # 벽 = 검정
    img = np.ascontiguousarray(img[::-1])                      # 위가 +y
    scale = max(1, int(round(max_px / max(w, h))))
    img = cv2.resize(img, (w * scale, h * scale), interpolation=cv2.INTER_NEAREST)

    def px(xy):
        xy = np.asarray(xy, dtype=float).reshape(-1, 2)
        return np.stack([(xy[:, 0] - ox) / res, h - 1 - (xy[:, 1] - oy) / res], axis=1) * scale

    return img, px


def _pt(p):
    return tuple(int(v) for v in np.round(p))


def _write(png, img):
    """임시 파일에 쓴 뒤 교체 (저장 중인 그림을 열어도 깨지지 않게)."""
    import cv2
    ok, buf = cv2.imencode('.png', img)
    if not ok:
        return None
    folder = os.path.dirname(os.path.abspath(png))
    os.makedirs(folder, exist_ok=True)
    with tempfile.NamedTemporaryFile(dir=folder, suffix='.png', delete=False) as tmp:
        tmp.write(buf.tobytes())
    os.chmod(tmp.name, 0o644)
    os.replace(tmp.name, png)
    return png


def map_png_for(map_file):
    """지도 파일 → 같은 폴더의 미리보기 이름 (track.map.zip → track.map.png)."""
    return os.path.splitext(os.path.expanduser(str(map_file)))[0] + '.png'


def save_map_png(png, course, start=None, note=''):
    """FrozenCourse(지도·센서 레이어·궤적) → 지도 미리보기 PNG. cv2가 없으면 None."""
    try:
        import cv2
    except ImportError:
        return None
    img, px = _base(course.grid)
    lane = np.asarray(course.lane_xy, dtype=float).reshape(-1, 2)
    for p in px(lane):
        cv2.circle(img, _pt(p), 1, (0, 200, 255), -1)          # 카메라 차선 = 노랑
    traj = np.array([(q.pose.position.x, q.pose.position.y) for q in course.reference.poses], dtype=float)
    if len(traj) >= 2:
        cv2.polylines(img, [np.round(px(traj)).astype(np.int32).reshape(-1, 1, 2)], False, (230, 160, 0), 1)
    if start is not None:
        cv2.circle(img, _pt(px(start)[0]), 6, (0, 170, 0), -1)
    text = 'black = wall, yellow = lane (camera), blue line = driven, green = start'
    cv2.putText(img, text, (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
    if note:
        cv2.putText(img, note, (8, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 2)
    return _write(png, img)


def save_course_png(png, grid_msg, path, speeds, start=None):
    """최적 경로를 목표 속도로 색칠한 코스 미리보기 PNG. cv2가 없으면 None."""
    try:
        import cv2
    except ImportError:
        return None
    img, px = _base(grid_msg)
    p = px(path)
    v = np.asarray(speeds, dtype=float)
    vn = (v - v.min()) / max(v.max() - v.min(), 1e-6)
    for i in range(len(p)):
        color = (int(255 * (1 - vn[i])), 0, int(255 * vn[i]))  # 파랑(느림) → 빨강(빠름)
        cv2.line(img, _pt(p[i]), _pt(p[(i + 1) % len(p)]), color, 2)
    if start is not None:
        cv2.circle(img, _pt(px(start)[0]), 6, (0, 170, 0), -1)
    cv2.putText(img, f'v {v.min():.1f}~{v.max():.1f} m/s (blue slow, red fast), green = start',
                (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 0, 0), 2)
    return _write(png, img)
