"""1바퀴 경로 기록과 출발선(gate) 통과 판정 (ROS 의존성 없음). 구현명세서 7.2 '기록'.

출발 pose p0와 진행 방향 h0로 가상의 출발선을 만든다. 매 pose에서 s = (p − p0)·h0의 부호가 음 → 양으로
바뀌고, 그 순간 횡거리 |(p − p0) × h0| < gate_half_width 이며, 직전 바퀴 이후 누적 거리 ≥ min_lap_length 이면
한 바퀴 완료.
"""
import math

import numpy as np


class LapRecorder:
    def __init__(self, record_ds=0.05, min_lap_length=15.0, gate_half_width=1.0):
        self.record_ds = float(record_ds)
        self.min_lap_length = float(min_lap_length)
        self.gate_half_width = float(gate_half_width)
        self.samples = []               # (x, y, yaw, t, mode)
        self.started = False
        self.p0 = None
        self.h0 = None
        self.laps = 0
        self.lap_start = [0]            # 각 바퀴가 시작하는 samples 인덱스
        self.dist_since_gate = 0.0
        self.total_dist = 0.0
        self._last_xy = None
        self._s_prev = 0.0

    def start(self, x, y, yaw, t, mode=''):
        self.p0 = np.array([x, y], dtype=float)
        self.h0 = np.array([math.cos(yaw), math.sin(yaw)])
        self.samples = [(float(x), float(y), float(yaw), float(t), str(mode))]
        self._last_xy = (float(x), float(y))
        self._s_prev = 0.0
        self.started = True

    def gate_coords(self, x, y):
        """(s, 횡거리): 출발선 기준 앞쪽 거리, 옆 거리."""
        rel = np.array([x, y]) - self.p0
        s = float(rel @ self.h0)
        lat = abs(float(self.h0[0] * rel[1] - self.h0[1] * rel[0]))
        return s, lat

    def reposition(self, x, y):
        """Resume the partial lap without counting a localization jump as travel."""
        self._last_xy = (x, y)
        self._s_prev, _ = self.gate_coords(x, y)
        self.dist_since_gate = 0.0

    def update(self, x, y, yaw, t, mode=''):
        """pose 하나 → 이번에 한 바퀴를 완료했으면 True."""
        if not self.started:
            raise RuntimeError('start()를 먼저 불러야 합니다')
        d = math.hypot(x - self._last_xy[0], y - self._last_xy[1])
        if d >= self.record_ds:
            self.samples.append((float(x), float(y), float(yaw), float(t), str(mode)))
            self.dist_since_gate += d
            self.total_dist += d
            self._last_xy = (float(x), float(y))
        s, lat = self.gate_coords(x, y)
        done = False
        if self._s_prev < 0.0 <= s and lat < self.gate_half_width and self.dist_since_gate >= self.min_lap_length:
            if self.samples[-1][:2] != (float(x), float(y)):
                self.samples.append((float(x), float(y), float(yaw), float(t), str(mode)))
            self.laps += 1
            self.lap_start.append(len(self.samples) - 1)
            self.dist_since_gate = 0.0
            done = True
        self._s_prev = s
        return done

    def lap_xy(self, lap=1):
        """lap번째 바퀴의 기록 점 (N,2). 시작점과 출발선 통과점을 포함."""
        if lap < 1 or lap > self.laps:
            raise ValueError(f'{lap}번째 바퀴는 아직 끝나지 않았습니다 (완료 {self.laps})')
        a, b = self.lap_start[lap - 1], self.lap_start[lap]
        return np.array([s[:2] for s in self.samples[a:b + 1]], dtype=float)

    def preview_xy(self, window_m=0.5):
        """기록 중 경로 미리보기 (이동평균). 표시용."""
        if len(self.samples) < 2:
            return np.array([s[:2] for s in self.samples], dtype=float).reshape(-1, 2)
        pts = np.array([s[:2] for s in self.samples], dtype=float)
        k = max(1, int(round(window_m / self.record_ds)) // 2)
        if len(pts) <= 2 * k:
            return pts
        c = np.cumsum(np.vstack([np.zeros((1, 2)), pts]), axis=0)
        mid = (c[2 * k + 1:] - c[:-(2 * k + 1)]) / (2 * k + 1)
        return np.vstack([pts[:k], mid, pts[-k:]])
