import sys

from geometry_msgs.msg import Pose, Quaternion
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty

from .motion_planning_interface import MotionPlanningInterface


class PickNode(Node):

    def __init__(self):
        super().__init__('pick_node')
        self.get_logger().info('Pick Node')
        self.mpi = MotionPlanningInterface(self)
        self._srv = self.create_service(Empty, 'pick', self.pick_callback)

        self.declare_parameter('box_names', ['table', 'target', 'obstacle'])
        self.box_names = self.get_parameter('box_names').value

        self.declare_parameter('table.position', [-1.0, -1.0, 0.0])
        self.table_position = self.get_parameter('table.position').value
        self.declare_parameter('table.size', [1.0, 1.0, 1.0])
        self.table_size = self.get_parameter('table.size').value
        self.declare_parameter('target.position', [0.0, 1.0, 0.0])
        self.target_position = self.get_parameter('target.position').value
        self.declare_parameter('target.size', [0.05, 0.05, 0.05])
        self.target_size = self.get_parameter('target.size').value
        self.declare_parameter('obstacle.position', [-1.0, 0.0, 0.0])
        self.obstacle_position = self.get_parameter('obstacle.position').value
        self.declare_parameter('obstacle.size', [0.05, 0.05, 0.05])
        self.obstacle_size = self.get_parameter('obstacle.size').value

    async def pick_callback(self, request, response):
        self.get_logger().info('Pick service called')
        self.get_logger().info(f'End-effector pose: {await self.mpi.robot_state.get_ee_pose()}')
        futures = self.mpi.planning_scene.load_from_parameters()

        # Moves the arm directly above the object
        goal_pose = Pose()

        goal_pose.position.x = self.target_position[0]
        goal_pose.position.y = self.target_position[1]
        goal_pose.position.z = self.target_position[2] + self.target_size[2] + 0.1
        goal_pose.orientation = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
        await self.mpi.motion_planning.plan_to_pose(goal_pose)
        self.get_logger().info(f'End-effector pose: {await self.mpi.robot_state.get_ee_pose()}')

        # Opens the Gripper
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_finger_joint1']
        goal_joint_state.position = [0.030]
        await self.mpi.motion_planning.plan_start_to_end(goal_joint_state,
                                                         execute=True,
                                                         group='hand')

        # Moves directly downwards until the object is between the grippers
        goal_pose = Pose()
        goal_pose.position.x = self.target_position[0]
        goal_pose.position.y = self.target_position[1]
        goal_pose.position.z = self.target_position[2] + 0.1
        goal_pose.orientation = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
        await self.mpi.motion_planning.plan_to_pose(goal_pose)

        # Close the grippers
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_finger_joint1']
        goal_joint_state.position = [0.025]
        await self.mpi.motion_planning.plan_start_to_end(goal_joint_state,
                                                         execute=True,
                                                         group='hand')

        # Remove the box from the scene
        # futures = self.mpi.planning_scene.remove_box('target')

        # Attaching a rectangle the size of the box to the end effector
        self.mpi.planning_scene.attach_object('target', 'fer_hand')

        # Lift the object slightly off the table
        await self.mpi.motion_planning.plan_to_named('ready')

        # Moves the object to the other side of the obstacle
        goal_pose.position.x = self.target_position[0]
        goal_pose.position.y = -self.target_position[1]
        goal_pose.position.z = self.target_position[2] + 0.1
        goal_pose.orientation = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
        await self.mpi.motion_planning.plan_to_pose(goal_pose)

        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_finger_joint1']
        goal_joint_state.position = [0.035]
        await self.mpi.motion_planning.plan_start_to_end(goal_joint_state,
                                                         execute=True,
                                                         group='hand')

        self.mpi.planning_scene.detach_object('target', 'fer_hand')

        goal_pose.position.x = self.target_position[0]
        goal_pose.position.y = -self.target_position[1]
        goal_pose.position.z = self.target_position[2] + self.target_size[2] + 0.1
        goal_pose.orientation = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
        await self.mpi.motion_planning.plan_to_pose(goal_pose)
        self.get_logger().info(f'End-effector pose: {await self.mpi.robot_state.get_ee_pose()}')

        await self.mpi.motion_planning.plan_to_named('ready')

        return response


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = PickNode()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
