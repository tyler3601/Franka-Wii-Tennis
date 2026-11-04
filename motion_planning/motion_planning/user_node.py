import rclpy
from rclpy.node import Node
from motion_planning.motion_planning.motion_planning_interface import (
    MotionPlanningInterface,
)


class UserNode(Node):
    def __init__(self):
        super().__init__('user_node')
        self.mpi = MotionPlanningInterface(self)
