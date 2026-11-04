import rclpy
from rclpy.node import Node
from motion_planning.motion_planning.motion_planning import MotionPlanning
from motion_planning.motion_planning.planning_scene import PlanningScene
from motion_planning.motion_planning.robot_state import RobotState


class MotionPlanningInterface:
    def __init__(self, node: Node):

        self.node = node
        self.motion_planning = MotionPlanning(node)
        self.planning_scene = PlanningScene(node)
        self.robot_state = RobotState(node)
