import random
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from wii_interfaces.msg import SwingType


class SamplePublisher(Node):

    def __init__(self):
        super().__init__('sample_publisher')
        self.publisher_ = self.create_publisher(SwingType, 'swing', 10)
        self.timer = self.create_timer(5.0, self.publish_swing)

    def publish_swing(self):
        """Publish a random swing command to test kinematics."""
        msg = SwingType()
        msg.timing = random.choice([0, 1, 2])
        msg.direction = random.choice([0, 1, 2])
        msg.power = 0.9
        msg.hand = random.choice([0, 1])
        self.publisher_.publish(msg)
        self.get_logger().info(f'Publishing: {msg}')


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SamplePublisher()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
