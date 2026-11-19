"""Publish a constant command using the HYU controller's /drive contract."""

# Copyright 2026 Hanyang University
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

from ackermann_msgs.msg import AckermannDriveStamped
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy
from rclpy.qos import HistoryPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions


class JoyTestDrivePublisher(Node):
    """Stand in for one autonomous controller during a joystick vehicle test."""

    def __init__(self):
        super().__init__('joy_test_drive_publisher')

        self.declare_parameter('drive_topic', '/drive')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('steering_angle', 0.0)
        self.declare_parameter('publish_rate', 40.0)
        self.declare_parameter('startup_delay', 1.0)

        self.drive_topic = str(self.get_parameter('drive_topic').value)
        self.frame_id = str(self.get_parameter('frame_id').value)
        self.speed = float(self.get_parameter('speed').value)
        self.steering_angle = float(
            self.get_parameter('steering_angle').value)
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.startup_delay = float(self.get_parameter('startup_delay').value)

        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate must be greater than zero')
        if self.startup_delay < 0.0:
            raise ValueError('startup_delay must not be negative')

        self.qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.publisher = None

        self.started_at = self.get_clock().now()
        self.blocked = False
        self.command_timer = None
        self.monitor_timer = None
        self.startup_timer = self.create_timer(0.1, self._try_start)

        self.get_logger().info(
            f'Waiting {self.startup_delay:.1f} s before claiming '
            f'{self.drive_topic}; do not run a controller publisher at the '
            'same time.'
        )

    def _other_publishers(self):
        publishers = self.get_publishers_info_by_topic(self.drive_topic)
        if self.publisher is None:
            return publishers

        own_name = self.get_name()
        own_namespace = self.get_namespace()
        other_publishers = [
            endpoint
            for endpoint in publishers
            if (
                endpoint.node_name != own_name
                or endpoint.node_namespace != own_namespace
            )
        ]
        if len(publishers) > 1 and not other_publishers:
            return publishers
        return other_publishers

    def _publisher_names(self, publishers):
        return ', '.join(
            f'{endpoint.node_namespace.rstrip("/")}/{endpoint.node_name}'
            for endpoint in publishers
        )

    def _try_start(self):
        if self.blocked:
            return

        elapsed = (self.get_clock().now() - self.started_at).nanoseconds / 1e9
        if elapsed < self.startup_delay:
            return

        other_publishers = self._other_publishers()
        if other_publishers:
            self.get_logger().error(
                f'Refusing to publish {self.drive_topic}: another publisher '
                f'is active: {self._publisher_names(other_publishers)}'
            )
            self.blocked = True
            return

        self.startup_timer.cancel()
        self.publisher = self.create_publisher(
            AckermannDriveStamped, self.drive_topic, self.qos)
        self.command_timer = self.create_timer(
            1.0 / self.publish_rate, self.publish_command)
        self.monitor_timer = self.create_timer(
            0.1, self._monitor_ownership)
        self.get_logger().info(
            f'Publishing {self.drive_topic} at {self.publish_rate:.1f} Hz: '
            f'speed={self.speed:.3f} m/s, '
            f'steering_angle={self.steering_angle:.3f} rad, '
            f'frame_id={self.frame_id}'
        )

    def _monitor_ownership(self):
        if self.blocked:
            return

        other_publishers = self._other_publishers()
        if not other_publishers:
            return

        self.publish_command(speed=0.0, steering_angle=0.0)
        self.command_timer.cancel()
        self.destroy_publisher(self.publisher)
        self.publisher = None
        self.blocked = True
        self.get_logger().error(
            f'Stopped the joy test because another {self.drive_topic} '
            f'publisher appeared: {self._publisher_names(other_publishers)}'
        )

    def publish_command(self, speed=None, steering_angle=None):
        """Publish one Ackermann command with a live controller-style header."""
        if self.publisher is None:
            return

        msg = AckermannDriveStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.drive.speed = self.speed if speed is None else speed
        msg.drive.steering_angle = (
            self.steering_angle
            if steering_angle is None
            else steering_angle
        )
        self.publisher.publish(msg)

    def publish_stop(self):
        """Publish a final zero command if this node acquired /drive."""
        if (
            self.publisher is not None
            and self.command_timer is not None
            and not self.command_timer.is_canceled()
        ):
            self.publish_command(speed=0.0, steering_angle=0.0)


def main(args=None):
    """Run the controller-equivalent joy test publisher."""
    rclpy.init(
        args=args,
        signal_handler_options=SignalHandlerOptions.NO,
    )
    node = JoyTestDrivePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.publish_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
