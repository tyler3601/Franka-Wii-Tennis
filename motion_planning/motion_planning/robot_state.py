import rclpy
from rclpy.node import Node


class RobotState:
    def __init__(self, node: Node):
        self.node = node
    