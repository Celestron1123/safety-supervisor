#!/usr/bin/env python3
# Copyright 2026 Elijah Potter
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
#
# This simple node publishes a synthetic LaserScan message and a
# Twist command message to demonstrate the safety supervisor's
# behavior in response to different obstacle distances.

import math

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanScenarioPublisher(Node):
    """Cycle a synthetic front obstacle through three safety zones."""

    def __init__(self):
        super().__init__('scan_scenario_publisher')
        self._scan_publisher = self.create_publisher(
            LaserScan, 'scan', qos_profile_sensor_data
        )
        self._command_publisher = self.create_publisher(
            Twist, 'cmd_vel_requested', 10
        )
        self._scenarios = [
            ('CLEAR', 2.0),
            ('WARNING', 0.75),
            ('STOPPED', 0.3),
        ]
        self._scenario_index = 0
        self._ticks = 0
        self.create_timer(0.1, self._publish)

    def _publish(self):
        name, obstacle_distance = self._scenarios[self._scenario_index]

        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = 'laser'
        scan.angle_min = -math.pi / 2.0
        scan.angle_max = math.pi / 2.0
        scan.angle_increment = math.pi / 180.0
        scan.range_min = 0.1
        scan.range_max = 10.0
        sample_count = round((scan.angle_max - scan.angle_min) / scan.angle_increment) + 1
        scan.ranges = [5.0] * sample_count
        scan.ranges[sample_count // 2] = obstacle_distance

        command = Twist()
        command.linear.x = 0.5

        self._scan_publisher.publish(scan)
        self._command_publisher.publish(command)

        self._ticks += 1
        if self._ticks >= 40:
            self._ticks = 0
            self._scenario_index = (self._scenario_index + 1) % len(self._scenarios)
            next_name, next_distance = self._scenarios[self._scenario_index]
            self.get_logger().info(
                f'Switching to {next_name}: obstacle at {next_distance:.2f} m'
            )


def main(args=None):
    rclpy.init(args=args)
    node = ScanScenarioPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
