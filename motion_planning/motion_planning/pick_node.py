import rclpy
import sys
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import Empty
from .motion_planning_interface import MotionPlanningInterface
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Pose, Point, Quaternion


class PickNode(Node):
    def __init__(self):
        super().__init__('pick_node')
        self.get_logger().info("Pick Node")
        self.mpi = MotionPlanningInterface(self)
        self._srv = self.create_service(Empty, 'pick', self.pick_callback)
        
        self.declare_parameter('box_names',['table','target', 'obstacle'])
        self.box_names = self.get_parameter('box_names').value

        self.declare_parameter('table.position', [-1.0, -1.0, 0.0])
        self.table_position = self.get_parameter('table.position').value
        self.declare_parameter('table.size', [1.0, 1.0, 1.0])
        self.table_size = self.get_parameter('table.size').value
        self.declare_parameter('target.position', [0.0, 1.0, 0.0])
        self.target_position = self.get_parameter('target.position').value
        self.declare_parameter('target.size',[0.05, 0.05, 0.05])
        self.target_size = self.get_parameter('target.size').value
        self.declare_parameter('obstacle.position',[-1.0, 0.0, 0.0])
        self.obstacle_position = self.get_parameter('obstacle.position').value
        self.declare_parameter('obstacle.size', [0.05, 0.05, 0.05])
        self.obstacle_size = self.get_parameter('obstacle.size').value

    async def pick_callback(self, request, response):
        # Moves the arm directly above the object
        
        # Opens the Gripper

        # Moves directly downwards until the object is between the grippers

        # Close the grippers

        # Lift the object slightly off the table

        # Attach a rectangle the size of the object to the end effector

        # Moves object to the other side of the obstacle

        # Releases object and detaches rectangle

        futures = self.mpi.planning_scene.load_from_parameters()
        # TESTING: run example motion plan
        goal_joint_state = JointState()
        goal_joint_state.name = ["fer_joint1", "fer_joint2", "fer_joint3", "fer_joint4", "fer_joint5", "fer_joint6", "fer_joint7"]
        goal_joint_state.position = [0.0, 0.0, 0.0, -0.25, 0.0, 2.0, 0.25]
        start_joint_config = JointState()
        start_joint_config.name = ["fer_joint1", "fer_joint2", "fer_joint3", "fer_joint4", "fer_joint5", "fer_joint6", "fer_joint7"]
        start_joint_config.position = [-1.22173048, -1.43117, -0.820305, -2.33874, -0.907571, 1.18682, 0.715585]
        await self.mpi.motion_planning.plan_start_to_end(goal_joint_state, start_joint_config, False)
        
        # goal_pose = Pose()
        # goal_pose.position.x = 0.5
        # goal_pose.position.y = -0.5
        # goal_pose.position.z = 0.5
        # goal_pose.orientation.x = -1.0
        # goal_pose.orientation.y = 0.0
        # goal_pose.orientation.z = 0.0
        # goal_pose.orientation.w = 0.0
        # await self.mpi.motion_planning.plan_to_pose(goal_pose, execute=True)

        # await self.mpi.motion_planning.plan_to_named("ready")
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
