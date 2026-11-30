"""MAP 조향 룩업 테이블. 차량 속도와 목표 횡가속도로 조향각을 찾는다."""

import math

import numpy as np


class SteeringLookup:
    def __init__(self, speeds, angles, accelerations):
        self.speeds = np.asarray(speeds, dtype=float)
        self.angles = np.asarray(angles, dtype=float)
        self.accelerations = np.asarray(accelerations, dtype=float)
        if (self.speeds.ndim != 1 or self.angles.ndim != 1
                or self.speeds.size < 2 or self.angles.size < 2
                or not np.isfinite(self.speeds).all() or not np.isfinite(self.angles).all()
                or self.speeds[0] <= 0.0 or self.angles[0] != 0.0
                or np.any(np.diff(self.speeds) <= 0.0) or np.any(np.diff(self.angles) < 0.0)
                or self.accelerations.shape != (self.angles.size, self.speeds.size)):
            raise ValueError('속도와 조향각 축이 유효하지 않은 조향 LUT')

        unique = np.r_[True, np.diff(self.angles) > 0.0]
        if not unique.all():
            duplicates = np.flatnonzero(~unique)
            if not np.allclose(self.accelerations[duplicates], self.accelerations[duplicates - 1],
                               equal_nan=True):
                raise ValueError('중복 조향각에서 횡가속도 값이 다릅니다')
            self.angles = self.angles[unique]
            self.accelerations = self.accelerations[unique]

        # Miru 형식에서는 각 속도에서 보정하지 않은 큰 조향각을 NaN으로 남긴다.
        valid = np.isfinite(self.accelerations)
        self.rows = valid.sum(axis=0)
        if np.any(np.isinf(self.accelerations)) or np.any(self.rows < 2):
            raise ValueError('속도별 조향 LUT 데이터가 부족합니다')
        for column, rows in enumerate(self.rows):
            values = self.accelerations[:rows, column]
            if (not np.isfinite(values).all() or values[0] != 0.0
                    or np.any(np.diff(values) < 0.0) or values[-1] <= 0.0):
                raise ValueError('속도별 횡가속도는 0에서 시작해 감소 없이 증가해야 합니다')

    @classmethod
    def from_csv(cls, path):
        """첫 행은 속도[m/s], 첫 열은 조향각[rad], 내부 값은 횡가속도[m/s²]."""
        table = np.genfromtxt(path, delimiter=',', dtype=float)
        if table.ndim != 2 or min(table.shape) < 3:
            raise ValueError('조향 LUT CSV에 속도 2개와 조향각 2개 이상이 필요합니다')
        return cls(table[0, 1:], table[1:, 0], table[1:, 1:])

    @classmethod
    def kinematic(cls, wheelbase, max_steer, max_speed):
        """자전거 모델로 만든 조향 테이블. course_sim과 같은 횡가속도 모델이다."""
        speeds = np.linspace(0.30, max(1.0, max_speed), 121)
        angles = np.linspace(0.0, max_steer, 81)
        return cls(speeds, angles, (np.tan(angles) / wheelbase)[:, None] * speeds[None, :] ** 2)

    def angle(self, lateral_accel, speed):
        """테이블의 속도 범위에서만 조회하고, 횡가속도는 보정된 최대값에서 포화한다."""
        speed = abs(speed)
        if (not math.isfinite(lateral_accel) or not math.isfinite(speed)
                or not self.speeds[0] <= speed <= self.speeds[-1]):
            return None
        upper = int(np.searchsorted(self.speeds, speed))
        if self.speeds[upper] == speed:
            response = self.accelerations[:self.rows[upper], upper]
        else:
            lower = upper - 1
            rows = min(self.rows[lower], self.rows[upper])
            fraction = (speed - self.speeds[lower]) / (self.speeds[upper] - self.speeds[lower])
            a, b = self.accelerations[:rows, lower], self.accelerations[:rows, upper]
            response = a + fraction * (b - a)
        if response[-1] <= 0.0:
            return None
        # 같은 횡가속도가 여러 조향각에 대응하면 가장 작은 조향각을 사용한다.
        increasing = np.r_[True, np.diff(response) > 0.0]
        magnitude = np.interp(abs(lateral_accel), response[increasing],
                              self.angles[:len(response)][increasing])
        return math.copysign(float(magnitude), lateral_accel)
