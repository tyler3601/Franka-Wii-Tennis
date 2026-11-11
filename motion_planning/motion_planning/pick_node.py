import sys

from geometry_msgs.msg import Pose, Quaternion
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty

from .motion_planning_interface import MotionPlanningInterface


class PickNode(Node):
    """
    ROS 2 node implementing a pick-and-place task using MoveIt 2.

    Provides a 'pick' service that triggers a sequence of robot motions to
    pick up a target object, move it around an obstacle, and release it at
    a different location.

    Uses MotionPlanningInterface to access motion planning, robot state,
    and planning scene functionality.

    Declares ROS 2 parameters describing the names, positions, and dimensions
    of collision objects in the planning scene:
        - box_names: Names of the collision objects.
        - table.position: Position of the table.
        - table.size: Dimensions of the table.
        - target.position: Position of the target object.
        - target.size: Dimensions of the target object.
        - obstacle.position: Position of the obstacle.
        - obstacle.size: Dimensions of the obstacle.

    The pick-and-place sequence consists of:
        1. Loading collision objects into the planning scene.
        2. Moving the end effector above the target.
        3. Opening the gripper.
        4. Moving the end effector down to the target.
        5. Closing the gripper to grasp the object.
        6. Attaching the target collision object to the end effector.
        7. Lifting and moving the object around the obstacle.
        8. Opening the gripper to release the object.
        9. Detaching the collision object from the end effector.
        10. Moving the robot back to its ready configuration.
    """
    def __init__(self):
        """
        Initialize the pick-and-place node and declare task parameters.

        Initializes the ROS 2 node with the name 'pick_node', creates a
        MotionPlanningInterface instance, and registers an Empty service
        named 'pick' to trigger the pick-and-place task.

        Declares and retrieves parameters defining the collision objects
        used in the planning scene, including their names, positions, and
        dimensions.

        ROS 2 interfaces:
            - Service server ('pick', Empty): Triggers the pick-and-place
              sequence when called.

        :returns: None
        :rtype: None
        """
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
        """
        Execute a pick-and-place task when the 'pick' service is called.

        Implements a sequence of motion planning and gripper commands to
        grasp the target object, move it around an obstacle, and release
        it at a new location.

        The task uses MotionPlanningInterface to interact with the following
        MoveIt 2 functionality:

            - Motion planning through the MoveGroup action client
              (/move_action).
            - Trajectory execution through the ExecuteTrajectory action client
              (/execute_trajectory).
            - End-effector pose retrieval through the GetPositionFK service
              (/compute_fk).
            - Inverse kinematics through the GetPositionIK service
              (/compute_ik).
            - Planning scene updates to load collision objects, attach the
              target object to the end effector, and detach it after placement.

        The gripper is controlled by planning joint-space trajectories for
        the 'hand' planning group using the 'fer_finger_joint1' joint.

        The target object is initially located using the target.position and
        target.size parameters. Its destination is on the opposite side of
        the obstacle along the Y-axis.

        :param request: Incoming Empty service request.
        :type request: std_srvs.srv.Empty.Request
        :param response: Empty service response returned after the task.
        :type response: std_srvs.srv.Empty.Response
        :returns: Service response after completing the pick-and-place sequence.
        :rtype: std_srvs.srv.Empty.Response
        """
        self.get_logger().info('Pick service called')
        self.get_logger().info(f'End-effector pose: {await self.mpi.robot_state.get_ee_pose()}')
        self.mpi.planning_scene.load_from_parameters()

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