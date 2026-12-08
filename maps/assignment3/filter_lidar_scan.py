#!/usr/bin/env python3
"""Normalize LD19 scan geometry and mask returns inside the rover body."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanFilter(Node):
    def __init__(self):
        super().__init__('mapping_scan_filter')
        self.publisher = self.create_publisher(LaserScan, '/scan_filtered', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.callback, qos_profile_sensor_data)

    def callback(self, scan):
        count = len(scan.ranges)
        if count < 2 or not (math.isfinite(scan.angle_increment) and scan.angle_increment > 0):
            return
        # All rays are sampled from the measured scan; no returns are invented.
        output = LaserScan()
        output.header = scan.header
        output.angle_min = scan.angle_min
        output.angle_max = scan.angle_max
        output.angle_increment = (scan.angle_max - scan.angle_min) / 499
        output.time_increment = scan.time_increment * (count - 1) / 499
        output.scan_time = scan.scan_time
        output.range_min = max(scan.range_min, 0.15)
        output.range_max = scan.range_max
        indices = [round(i * (count - 1) / 499) for i in range(500)]
        output.ranges = [scan.ranges[i] if math.isfinite(scan.ranges[i]) and
                         output.range_min <= scan.ranges[i] <= output.range_max
                         else float('inf') for i in indices]
        if len(scan.intensities) == count:
            output.intensities = [scan.intensities[i] for i in indices]
        self.publisher.publish(output)


def main():
    rclpy.init()
    node = ScanFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
