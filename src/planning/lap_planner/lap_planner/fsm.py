"""lap_planner 상태 기계 (ROS 의존성 없음). 구현명세서 7.2 '상태 기계'.

WAIT_START → RECORD: 속도 > start_speed (출발 pose 저장)
RECORD → BUILD: 1바퀴 완료
BUILD → REPEAT (성공, enable_repeat) / RECORD_ONLY (성공, enable_repeat=false) / FAILED (실패)
첫 바퀴 이후에는 랩 집계가 계속되고 주행 상태는 유지된다.
REPEAT 외에서는 /repeat/active = false.
"""

WAIT_START = 'WAIT_START'
RECORD = 'RECORD'
BUILD = 'BUILD'
REPEAT = 'REPEAT'
RECORD_ONLY = 'RECORD_ONLY'
FAILED = 'FAILED'


class LapFSM:
    def __init__(self, enable_repeat=False, start_speed=0.3):
        self.enable_repeat = bool(enable_repeat)
        self.start_speed = float(start_speed)
        self.state = WAIT_START
        self.history = [WAIT_START]

    def _go(self, s):
        if s != self.state:
            self.state = s
            self.history.append(s)
            return True
        return False

    def should_start(self, speed):
        return self.state == WAIT_START and abs(speed) > self.start_speed

    def load_course(self):
        return self._go(REPEAT)

    def started(self):
        return self._go(RECORD)

    def lap_completed(self, laps):
        """recorder가 바퀴 완료를 알릴 때. → 상태가 바뀌었으면 True."""
        if self.state == RECORD and laps == 1:
            return self._go(BUILD)
        return False

    def build_finished(self, ok):
        if self.state != BUILD:
            return False
        if not ok:
            return self._go(FAILED)
        return self._go(REPEAT if self.enable_repeat else RECORD_ONLY)
