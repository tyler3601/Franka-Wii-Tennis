import rclpy
from rclpy.node import Node
import moveit.planning_interface.move_group_interface


class MotionPlanning:
    def __init__(self, node: Node):
        self.node = node
