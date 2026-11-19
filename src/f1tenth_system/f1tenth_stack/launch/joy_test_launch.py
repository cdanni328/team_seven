#!/usr/bin/env python3
#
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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """Publish a controller-equivalent /drive command beside vehicle bringup."""
    speed = LaunchConfiguration('speed')
    steering_angle = LaunchConfiguration('steering_angle')
    publish_rate = LaunchConfiguration('publish_rate')

    drive_publisher = Node(
        package='f1tenth_stack',
        executable='joy_test_drive_publisher',
        name='joy_test_drive_publisher',
        parameters=[{
            'drive_topic': '/drive',
            'frame_id': 'base_link',
            'speed': ParameterValue(speed, value_type=float),
            'steering_angle': ParameterValue(
                steering_angle, value_type=float),
            'publish_rate': ParameterValue(publish_rate, value_type=float),
        }],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'speed',
            default_value='1.0',
            description='Constant autonomous test speed in m/s.',
        ),
        DeclareLaunchArgument(
            'steering_angle',
            default_value='0.0',
            description='Constant autonomous test steering angle in radians.',
        ),
        DeclareLaunchArgument(
            'publish_rate',
            default_value='40.0',
            description='Controller-equivalent /drive publication rate in Hz.',
        ),
        drive_publisher,
    ])
