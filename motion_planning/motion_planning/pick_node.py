import rclpy
import sys
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from .motion_planning_interface import MotionPlanningInterface


class PickNode(Node):
    def __init__(self):
        super().__init__('pick_node')
        self.get_logger().info("Pick Node")
        self.mpi = MotionPlanningInterface(self)

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = PickNode()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main(sys.argv)