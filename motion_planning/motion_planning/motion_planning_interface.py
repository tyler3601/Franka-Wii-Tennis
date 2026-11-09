import rclpy
from rclpy.node import Node
from .motion_planning import MotionPlanning
from .planning_scene import PlanningScene
from .robot_state import RobotState


class MotionPlanningInterface:
    def __init__(self, node: Node):
        self.node = node
        self.planning_scene = PlanningScene(node)
        self.robot_state = RobotState(node)
        self.motion_planning = MotionPlanning(node, self.robot_state)

        self.motion_planning.plan_start_to_end("test", "test")