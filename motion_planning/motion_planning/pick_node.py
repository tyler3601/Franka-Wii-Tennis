import rclpy
import sys
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import Empty
from .motion_planning_interface import MotionPlanningInterface
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose


class PickNode(Node):
    def __init__(self):
        super().__init__('pick_node')
        self.get_logger().info("Pick Node")
        self.mpi = MotionPlanningInterface(self)
        self._srv = self.create_service(Empty, 'pick', self.pick_callback)

    async def pick_callback(self, request, response):
        # TESTING: run example motion plan
        # goal_joint_state = JointState()
        # goal_joint_state.name = ["fer_joint1", "fer_joint2", "fer_joint3", "fer_joint4", "fer_joint5", "fer_joint6", "fer_joint7"]
        # goal_joint_state.position = [-1.22173048, -1.43117, -0.820305, -2.33874, -0.907571, 1.18682, 0.715585]
        # await self.mpi.motion_planning.plan_start_to_end(goal_joint_state, "test")
        goal_pose = Pose()
        goal_pose.position.x = 0.5
        goal_pose.position.y = -0.5
        goal_pose.position.z = 0.5
        goal_pose.orientation.x = -1.0
        goal_pose.orientation.y = 0.0
        goal_pose.orientation.z = 0.0
        goal_pose.orientation.w = 0.0
        await self.mpi.motion_planning.plan_to_pose(goal_pose, True)
        self.get_logger().info("Testing")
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