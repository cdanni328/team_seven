#!/usr/bin/env python3
"""주행 중 현재 속도를 터미널 한 줄에 계속 갱신해서 보여 준다.

  source ~/team_seven/install/setup.bash
  python3 ~/team_seven/scripts/speed_monitor.py            # 10 Hz 갱신
  python3 ~/team_seven/scripts/speed_monitor.py --log      # 줄을 덮어쓰지 않고 매번 새 줄로 (기록용)

표시: 실측 속도(/odom), 이번 실행 최고 속도, 명령 속도(/drive), 제어기(/source), premapped 상태(/lap_planner/request),
지도 정합(/track_slam/localization_ok). 2 s 넘게 안 들어온 값은 '-'로 표시한다.
"""
import argparse
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, String

STALE = 2.0  # [s]


class SpeedMonitor(Node):
    def __init__(self, log_mode, rate):
        super().__init__('speed_monitor')
        self.log_mode = log_mode
        self.v = self.cmd = self.source = self.request = self.loc = None
        self.t = {}
        self.v_max = 0.0
        qos = qos_profile_sensor_data   # 신뢰성 있는(reliable) 발행자와도 연결된다
        self.create_subscription(Odometry, '/odom', self.on_odom, qos)
        self.create_subscription(AckermannDriveStamped, '/drive', self.on_drive, qos)
        self.create_subscription(String, '/source', lambda m: self.put('source', m.data), qos)
        self.create_subscription(String, '/lap_planner/request', lambda m: self.put('request', m.data), qos)
        self.create_subscription(Bool, '/track_slam/localization_ok', lambda m: self.put('loc', m.data), qos)
        self.create_timer(1.0 / rate, self.show)

    def put(self, name, value):
        setattr(self, name, value)
        self.t[name] = time.monotonic()

    def on_odom(self, msg):
        v = float(msg.twist.twist.linear.x)
        self.put('v', v)
        self.v_max = max(self.v_max, v)

    def on_drive(self, msg):
        self.put('cmd', float(msg.drive.speed))

    def fresh(self, name):
        return name in self.t and time.monotonic() - self.t[name] < STALE

    def show(self):
        def num(name):
            return f'{getattr(self, name):+5.2f}' if self.fresh(name) else '  -  '

        def txt(name, width):
            return f'{str(getattr(self, name)):<{width}}' if self.fresh(name) else f'{"-":<{width}}'

        loc = ('OK ' if self.loc else 'LOST') if self.fresh('loc') else '-   '
        line = (f'속도 {num("v")} m/s  (최고 {self.v_max:4.2f})  명령 {num("cmd")} m/s  '
                f'제어기 {txt("source", 8)} 상태 {txt("request", 9)} 정합 {loc}')
        if self.log_mode:
            print(time.strftime('%H:%M:%S ') + line, flush=True)
        else:
            print('\r' + line + '   ', end='', flush=True)


def main():
    ap = argparse.ArgumentParser(description='주행 중 현재 속도 표시')
    ap.add_argument('--log', action='store_true', help='한 줄 갱신 대신 매번 새 줄로 출력')
    ap.add_argument('--rate', type=float, default=None, help='갱신 주기 [Hz] (기본 10, --log면 2)')
    args = ap.parse_args()
    rclpy.init()
    node = SpeedMonitor(args.log, args.rate or (2.0 if args.log else 10.0))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        print(f'\n이번 실행 최고 속도: {node.v_max:.2f} m/s')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
