"""Relay the recorded odometry transform while SLAM owns map -> odom."""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from tf2_msgs.msg import TFMessage


class MazeTf(Node):
    def __init__(self):
        super().__init__('maze_tf')
        self.transforms = self.create_publisher(TFMessage, '/tf', 100)
        playback_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(TFMessage, '/recorded_tf', self.relay_odometry, playback_qos)

    def relay_odometry(self, message):
        odometry = [
            transform for transform in message.transforms
            if (transform.header.frame_id, transform.child_frame_id) == ('odom', 'base_footprint')
        ]
        if odometry:
            self.transforms.publish(TFMessage(transforms=odometry))


def main():
    rclpy.init()
    node = MazeTf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
