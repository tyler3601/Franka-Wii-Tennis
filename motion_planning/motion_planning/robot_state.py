from moveit_msgs.srv import GetPlanningScene, GetPositionFK, GetPositionIK
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from sensor_msgs.msg import JointState


class RobotState:
    """
    Provides access to the robot's current state and performs forward and
    inverse kinematics calculations using MoveIt 2.

    Subscribes to the /joint_states topic to maintain an updated copy of the
    robot's joint configuration. Creates service clients for retrieving the
    planning scene, calculating forward kinematics, and calculating inverse
    kinematics.

    The class provides functionality for retrieving the current robot state,
    obtaining the end-effector pose, and calculating joint configurations
    corresponding to desired end-effector poses.
    """
    def __init__(self, node: Node):
        """
        Initialize the robot state interface and create ROS 2 communication interfaces.

        Creates the following ROS 2 interfaces:

            Subscribers:
                - /joint_states (JointState): Receives updates to the robot's
                  joint positions and stores the latest message.

            Service clients:
                - /compute_ik (GetPositionIK): Calculates inverse kinematics
                  to determine joint configurations for desired end-effector poses.
                - /compute_fk (GetPositionFK): Calculates forward kinematics
                  to determine end-effector poses from joint configurations.
                - /get_planning_scene (GetPlanningScene): Retrieves the current
                  MoveIt planning scene, including the robot state.

        All interfaces use a shared MutuallyExclusiveCallbackGroup to prevent
        concurrent execution of their callbacks.

        :param node: ROS 2 node used to create subscribers and service clients.
        :type node: Node
        :returns: None
        :rtype: None
        """
        self.node = node
        self.current_joint_states = None
        self.callback_group = MutuallyExclusiveCallbackGroup()

        # SUBSCRIBERS
        self.joint_state_subscriber = self.node.create_subscription(
            JointState,
            '/joint_states',
            self.joint_state_callback,
            10,
            callback_group=self.callback_group
        )
        # CLIENTS
        self.ik_client = self.node.create_client(
            GetPositionIK,
            '/compute_ik',
            callback_group=self.callback_group
        )
        self.fk_client = self.node.create_client(
            GetPositionFK,
            '/compute_fk',
            callback_group=self.callback_group
        )
        self.gps_client = self.node.create_client(
            GetPlanningScene,
            '/get_planning_scene',
            callback_group=self.callback_group
        )

    async def get_robot_state(self):
        """
        Retrieve the current robot state from the MoveIt planning scene.

        Sends a GetPlanningScene service request to the /get_planning_scene
        service using the corresponding service client. Returns the robot
        state contained in the resulting planning scene.

        :returns: Current robot state, including its joint configuration.
        :rtype: moveit_msgs.msg.RobotState
        """
        request = GetPlanningScene.Request()
        response = await self.gps_client.call_async(request)
        return response.scene.robot_state

    async def joint_state_callback(self, msg):
        self.current_joint_states = msg

    async def get_ee_pose(self):
        """
        Retrieve the current end-effector pose using forward kinematics.

        Calls FK_calculation() without specifying a joint configuration,
        causing the calculation to use the most recently received joint
        states from the /joint_states subscriber.

        :returns: Current end-effector pose in the base reference frame.
        :rtype: PoseStamped
        """
        return await self.FK_calculation()

    async def FK_calculation(self, joint_states=None):
        """
        Calculate the end-effector pose using forward kinematics.

        Constructs a GetPositionFK service request specifying the base frame
        as the reference frame and 'fer_hand' as the end-effector link.
        Sends the request to the /compute_fk service using the corresponding
        service client.

        If no joint configuration is provided, uses the most recently
        received joint states from the /joint_states subscriber.

        :param joint_states: Joint configuration to use for the forward
            kinematics calculation. If omitted, uses the latest stored
            joint states.
        :type joint_states: JointState or None
        :returns: Calculated end-effector pose if the request succeeds.
            Otherwise, returns the service response containing the error code.
        :rtype: PoseStamped or moveit_msgs.srv.GetPositionFK.Response
        """
        if joint_states is None:
            joint_states = self.current_joint_states

        request = GetPositionFK.Request()
        request.header.frame_id = 'base'
        request.fk_link_names = ['fer_hand']
        request.robot_state.joint_state = joint_states
        response = await self.fk_client.call_async(request)
        if response.error_code.val == 1:  # Success
            pose = response.pose_stamped[0]
            return pose
        else:
            print('Error: Failed to calculate FK')
            return response

    async def IK_calculation(self, pose=None):
        """
        Calculate the joint configuration required to reach a desired pose.

        Constructs a GetPositionIK service request specifying 'fer_arm' as
        the planning group and 'fer_hand' as the end-effector link.
        Uses the most recently received joint states as the initial robot
        configuration for the inverse kinematics calculation.

        If no target pose is provided, retrieves the current end-effector
        pose using get_ee_pose().

        Sends the request to the /compute_ik service using the corresponding
        service client.

        :param pose: Desired end-effector pose. If omitted, uses the current
            end-effector pose obtained through forward kinematics.
        :type pose: Pose or PoseStamped or None
        :returns: Calculated joint configuration if the inverse kinematics
            request succeeds. Otherwise, returns the service response
            containing the error code.
        :rtype: JointState or moveit_msgs.srv.GetPositionIK.Response
        """
        if pose is None:
            pose = await self.get_ee_pose()

        request = GetPositionIK.Request()
        request.ik_request.group_name = 'fer_arm'
        request.ik_request.ik_link_name = 'fer_hand'
        request.ik_request.robot_state.joint_state = self.current_joint_states
        request.ik_request.pose_stamped.pose = pose

        response = await self.ik_client.call_async(request)

        if response.error_code.val == 1:  # Success
            return response.solution.joint_state
        else:
            self.node.get_logger().info('IK Calculation Error')
            return response
