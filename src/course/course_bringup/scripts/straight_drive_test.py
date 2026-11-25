#!/usr/bin/env python3
"""
Autonomous straight-line distance test for odometry calibration / slip measurement.

Drives dead straight (steering = 0) at a fixed speed until /odom reports that the
target distance has been travelled, then commands a stop and waits for the car to
come to rest. It prints the FINAL odom distance once stopped so you can compare it
against a tape-measure of the actual start->rest distance.

  odom says X m   vs   tape says Y m
    mean over repeats  -> systematic bias  -> fix speed_to_erpm_gain
    spread over repeats -> random noise

  new speed_to_erpm_gain = old gain * X / Y   (average of 3+ runs)

Copied from Miru_reference (monte_carlo_localization/scripts). team_seven changes:
default speed 7.0 -> 1.0 m/s and distance 10.0 -> 5.0 m (new car, not yet calibrated).

  ros2 run course_bringup straight_drive_test.py --ros-args -p distance:=5.0 -p speed:=1.0

Publishes AckermannDriveStamped to /drive (mux 'navigation', priority 10). The joystick
(teleop, priority 100) always overrides, so grabbing the joystick = emergency stop.

Params:
  distance      (5.0)  : target odom distance [m]
  speed         (1.0)  : drive speed [m/s]
  countdown     (3)    : seconds before driving starts
  drive_topic   (/drive)
  odom_topic    (/odom)
  max_time      (0.0)  : hard time limit [s]; 0 = auto (2x expected + 3)

SAFETY: no acceleration limiting downstream. The car jumps toward target speed.
Use a long clear run, be ready to grab the joystick to abort.
"""
import math
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped


class StraightDriveTest(Node):
    def __init__(self):
        super().__init__('straight_drive_test')
        self.distance = float(self.declare_parameter('distance', 5.0).value)
        self.speed = float(self.declare_parameter('speed', 1.0).value)
        self.countdown = int(self.declare_parameter('countdown', 3).value)
        drive_topic = self.declare_parameter('drive_topic', '/drive').value
        odom_topic = self.declare_parameter('odom_topic', '/odom').value
        mt = float(self.declare_parameter('max_time', 0.0).value)
        self.max_time = mt if mt > 0 else (2.0 * self.distance / max(self.speed, 0.1) + 3.0)

        self.start = None          # (x, y) at drive start
        self.cur = None            # latest (x, y)
        self.cur_v = 0.0
        self.state = 'WAIT_ODOM'   # WAIT_ODOM -> COUNTDOWN -> DRIVE -> STOP -> DONE
        self.t_state = self.get_clock().now()
        self.t_drive = None
        self.final_dist = None

        self.pub = self.create_publisher(AckermannDriveStamped, drive_topic, 10)
        self.create_subscription(Odometry, odom_topic, self.odom_cb, 20)
        self.create_timer(0.02, self.loop)   # 50 Hz control
        self.get_logger().info(
            f"straight test: distance={self.distance} m, speed={self.speed} m/s "
            f"-> publishing {drive_topic}. Waiting for {odom_topic}...")

    def odom_cb(self, msg):
        self.cur = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        self.cur_v = msg.twist.twist.linear.x
        if self.state == 'WAIT_ODOM':
            self.start = self.cur
            self.state = 'COUNTDOWN'
            self.t_state = self.get_clock().now()
            self.get_logger().info(f"odom locked. Starting in {self.countdown} s ...")

    def dist(self):
        if self.start is None or self.cur is None:
            return 0.0
        return math.hypot(self.cur[0] - self.start[0], self.cur[1] - self.start[1])

    def drive(self, v):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drive.steering_angle = 0.0
        m.drive.speed = float(v)
        self.pub.publish(m)

    def elapsed(self):
        return (self.get_clock().now() - self.t_state).nanoseconds * 1e-9

    def loop(self):
        if self.state == 'WAIT_ODOM':
            return

        if self.state == 'COUNTDOWN':
            self.drive(0.0)
            if self.elapsed() >= self.countdown:
                self.state = 'DRIVE'
                self.t_state = self.get_clock().now()
                self.t_drive = self.get_clock().now()
                self.get_logger().info(f">>> DRIVING at {self.speed} m/s toward {self.distance} m")
            else:
                self.get_logger().info(f"  starting in {self.countdown - self.elapsed():.0f} ...",
                                       throttle_duration_sec=0.9)
            return

        if self.state == 'DRIVE':
            d = self.dist()
            self.drive(self.speed)
            self.get_logger().info(f"  odom distance: {d:5.2f} / {self.distance} m  (v={self.cur_v:.1f})",
                                   throttle_duration_sec=0.2)
            over_time = (self.get_clock().now() - self.t_drive).nanoseconds * 1e-9 > self.max_time
            if d >= self.distance or over_time:
                if over_time:
                    self.get_logger().warn("max_time reached before target - stopping")
                self.state = 'STOP'
                self.t_state = self.get_clock().now()
                self.get_logger().info(">>> STOP commanded, coasting to rest ...")
            return

        if self.state == 'STOP':
            self.drive(0.0)
            if abs(self.cur_v) < 0.1 and self.elapsed() > 0.3:
                self.final_dist = self.dist()
                self.state = 'DONE'
                self.get_logger().info("=" * 52)
                self.get_logger().info(f"  ODOM final distance = {self.final_dist:.3f} m")
                self.get_logger().info(f"  -> now tape-measure start->rest and compare.")
                self.get_logger().info("=" * 52)
            return

        if self.state == 'DONE':
            self.drive(0.0)   # keep holding stop


def main():
    rclpy.init()
    node = StraightDriveTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # best-effort stop on exit
        try:
            for _ in range(5):
                node.drive(0.0)
        except Exception:
            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
