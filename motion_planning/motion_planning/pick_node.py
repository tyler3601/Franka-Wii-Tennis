import rclpy
import sys
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import Empty
from .motion_planning_interface import MotionPlanningInterface


class PickNode(Node):
    def __init__(self):
        super().__init__('pick_node')
        self.get_logger().info("Pick Node")
        self.mpi = MotionPlanningInterface(self)
        self._srv = self.create_service(Empty, 'pick', self.pick_callback)

    async def pick_callback(self, request, response):
        # TESTING: run example motion plan
        pose = await self.mpi.robot_state.get_ee_pose()
        self.get_logger().info(str(pose))
        
        await self.mpi.motion_planning.plan_start_to_end([-1.22173048, -1.43117, -0.820305, -2.33874, -0.907571, 1.18682, 0.715585], "test")     
        pose = await self.mpi.robot_state.get_ee_pose()   
        self.get_logger().info(str(pose))
        return response

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = PickNode()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main(sys.argv)