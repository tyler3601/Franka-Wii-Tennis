from geometry_msgs.msg import Vector3
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, WorkspaceParameters
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.srv._get_position_ik import GetPositionIK_Response
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from sensor_msgs.msg import JointState
from sensor_msgs.msg._joint_state import JointState
from std_msgs.msg import Header

from .robot_state import RobotState


class MotionPlanning:

    def __init__(self, node: Node, robot_state: RobotState):
        self.node = node
        self.trajectory_to_execute = None
        self.robot_state = robot_state
        self.callback_group = MutuallyExclusiveCallbackGroup()
        # Action client for move_action
        self.move_group_client = ActionClient(self.node, MoveGroup,
                                              '/move_action',
                                              callback_group=self.callback_group)
        self.trajectory_client = ActionClient(self.node, ExecuteTrajectory,
                                              '/execute_trajectory',
                                              callback_group=self.callback_group)
        self.cartesian_client = self.node.create_client(GetCartesianPath,
                                                        '/compute_cartesian_path',
                                                        callback_group=self.callback_group)
        self.joint_names = ['fer_joint1', 'fer_joint2', 'fer_joint3', 'fer_joint4',
                            'fer_joint5', 'fer_joint6', 'fer_joint7']

    async def plan_start_to_end(self, goal_joint_config, start_joint_config=None,
                                execute=True, group='fer_arm'):
        # goal_joint_config and start_joint_config are lists of floats

        # Create a MoveGroup action goal to call move_action
        goal_msg = MoveGroup.Goal()
        # The first parameter of goal_msg is motion_plan_request
        motion_plan_request = MotionPlanRequest()

        # Workspace parameters defining the limits of where the robot can move
        workspace_parameters = WorkspaceParameters()
        workspace_parameters.header = Header(stamp=self.node.get_clock().now().to_msg(),
                                             frame_id='base')
        workspace_parameters.min_corner = Vector3(x=-1.0, y=-1.0, z=-1.0)
        workspace_parameters.max_corner = Vector3(x=1.0, y=1.0, z=1.0)

        # Setup where we want to go by creating JointConstraint objects
        joint_constraints = []
        for i in range(len(goal_joint_config.name)):
            joint_constraints.append(JointConstraint(
                                                     joint_name=goal_joint_config.name[i],
                                                     position=goal_joint_config.position[i],
                                                     tolerance_above=0.001,
                                                     tolerance_below=0.001))

        motion_plan_request.goal_constraints = [Constraints(joint_constraints=joint_constraints)]

        # The group of joints that we are moving
        motion_plan_request.group_name = group
        # Maximum number of planning attempts and the time we allow for planning
        motion_plan_request.num_planning_attempts = 10
        motion_plan_request.allowed_planning_time = 5.0
        # Not sure what this means yet, it's what the Rviz moveit extension uses though!
        motion_plan_request.pipeline_id = 'ompl'
        # Other constants
        motion_plan_request.max_velocity_scaling_factor = 0.1
        motion_plan_request.max_acceleration_scaling_factor = 0.1
        motion_plan_request.max_cartesian_speed = 0.0
        motion_plan_request.smoothness_level = 0.0
        # Change the starting joint state if user provides one
        if start_joint_config:
            start_state = await self.robot_state.get_robot_state()
            start_state.joint_state = start_joint_config
            motion_plan_request.start_state = start_state

        goal_msg.request = motion_plan_request
        goal_msg.planning_options.plan_only = not execute
        goal_msg.planning_options.look_around = False
        goal_msg.planning_options.replan = False

        # BEGIN_CITATION [2]
        # Call the action
        goal_future = self.move_group_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        goal_handle = await goal_future
        if not goal_handle.accepted:
            self.node.get_logger().info('Goal rejected :(')
            return

        self.node.get_logger().info('Goal accepted :)')
        self.result = await goal_handle.get_result_async()
        if execute is False:
            self.trajectory_to_execute = self.result.result.planned_trajectory
        self.node.get_logger().info('Got results!')
        # END_CITATION

    async def plan_cartesian_path(self,
                                  goal_pose,
                                  starting_pose=None,
                                  execute=True,
                                  group='fer_arm'):
        request = GetCartesianPath.Request()
        request.header.frame_id = 'base'
        request.header.stamp = self.node.get_clock().now().to_msg()
        if starting_pose:
            start_state = await self.robot_state.get_robot_state()
            joint_state = await self.robot_state.IK_calculation(starting_pose)
            start_state.joint_state = joint_state
            request.start_state = start_state
        request.group_name = group
        request.waypoints = [goal_pose]
        request.max_step = 0.01
        request.avoid_collisions = True
        # Should we use request.max_cartesian_speed?
        response = await self.cartesian_client.call_async(request)

        if execute:
            # Call the action
            goal_msg = ExecuteTrajectory.Goal()
            goal_msg.trajectory = response.solution

            goal_future = self.trajectory_client.send_goal_async(
                goal_msg,
                feedback_callback=self.feedback_callback
            )
            goal_handle = await goal_future
            if not goal_handle.accepted:
                self.node.get_logger().info('Goal rejected :(')
                return

            self.node.get_logger().info('Goal accepted :)')
            self.result = await goal_handle.get_result_async()
        else:
            self.trajectory_to_execute = response.solution

    async def plan_to_pose(self, goal_pose, start_joint_state=None, execute=True):
        goal_joint_state = await self.robot_state.IK_calculation(goal_pose)
        await self.plan_start_to_end(goal_joint_state, start_joint_state, execute=execute)

    async def plan_to_named(self, named_config, start_joint_state=None, execute=True):
        saved_configurations = {
            'ready': JointState(name=self.joint_names,
                                position=[0, -0.785398, 0, -2.35619449, 0, 1.5708, 0.785398]),
            'extended': JointState(name=self.joint_names,
                                   position=[0, 0, 0, -0.10472, 0, 1.5708, 0.785398])
        }
        await self.plan_start_to_end(
            saved_configurations[named_config],
            start_joint_config=start_joint_state,
            execute=execute
        )

    async def execute_saved_plan(self):
        if self.trajectory_to_execute is None:
            self.node.get_logger().error('No saved trajectory!')
            return
        # Call the action
        goal_msg = ExecuteTrajectory.Goal()
        goal_msg.trajectory = self.trajectory_to_execute

        goal_future = self.trajectory_client.send_goal_async(
            goal_msg,
            feedback_callback=self.feedback_callback
        )
        goal_handle = await goal_future
        if not goal_handle.accepted:
            self.node.get_logger().info('Goal rejected :(')
            return

        self.node.get_logger().info('Goal accepted :)')
        self.result = await goal_handle.get_result_async()

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.node.get_logger().info('Received feedback: {0}'.format(feedback.state))
