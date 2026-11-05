import rclpy
from rclpy.node import Node
from motion_planning.motion_planning.motion_planning_interface import (
    MotionPlanningInterface,
)


class PickNode(Node):
    def __init__(self):
        super().__init__('pick_node')
        self.mpi = MotionPlanningInterface(self)
