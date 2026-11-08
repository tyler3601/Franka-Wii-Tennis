import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetPlanningScene
from moveit_msgs.msg import MotionPlanRequest, Constraints, JointConstraint, WorkspaceParameters
from geometry_msgs.msg import Vector3
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from .robot_state import RobotState


class MotionPlanning:
    def __init__(self, node: Node):
        self.node = node
        self.joint_names = ["fer_joint1", "fer_joint2", "fer_joint3", "fer_joint4", "fer_joint5", "fer_joint6", "fer_joint7"]
        self.trajectory_to_execute = None

        # Action client for move_action
        self.move_group_client = ActionClient(self.node, MoveGroup, 'move_action')

        # Create a service client to get the planning scene
        self.planning_scene_client = self.node.create_client(GetPlanningScene, 
                                                                  '/get_planning_scene')
        while not self.planning_scene_client.wait_for_service(timeout_sec=1.0):
            self.node.get_logger().info('service not available, waiting again...')
        
    def plan_start_to_end(self, goal_joint_config, start_joint_config=None):
        # goal_joint_config and start_joint_config are messages of type JointState
        # Example goal_joint_config
        goal_joint_config = [-1.22173048, -1.43117, -0.820305, -2.33874, -0.907571, 1.18682, 0.715585]

        # if start_joint_config is None:
        #     req = GetPlanningScene.Request()
        #     self.future = self.planning_scene_client.call_async(req)
        #     self.future.add_done_callback(self.service_response_callback)
        #     self.node.get_logger().info(str(self.node.planning_scene_client.call(req).scene))
        # else:
        # Call the move_group action
        goal_msg = MoveGroup.Goal()
        motion_plan_request = MotionPlanRequest()

        # Workspace parameters
        workspace_parameters = WorkspaceParameters()
        workspace_parameters.header = Header(stamp=self.node.get_clock().now().to_msg(), frame_id="base")
        workspace_parameters.min_corner = Vector3(x=-1.0, y=-1.0, z=-1.0)
        workspace_parameters.max_corner = Vector3(x=1.0, y=1.0, z=1.0)
        motion_plan_request.group_name = "fer_arm"
        motion_plan_request.num_planning_attempts = 10
        motion_plan_request.allowed_planning_time = 5.0
        motion_plan_request.pipeline_id = 'ompl'
        motion_plan_request.max_velocity_scaling_factor = 0.1
        motion_plan_request.max_acceleration_scaling_factor = 0.1
        motion_plan_request.max_cartesian_speed = 0.0
        motion_plan_request.smoothness_level = 0.0


        # TODO: start_state is left blank for now so the function uses the robot's current configuration
        joint_constraints = []
        for i in range(len(self.joint_names)):
            joint_constraints.append(JointConstraint(joint_name=self.joint_names[i], position=goal_joint_config[i], tolerance_above=0.01, tolerance_below=0.01))
        
        motion_plan_request.goal_constraints = [Constraints(joint_constraints=joint_constraints)]

        goal_msg.request = motion_plan_request
        goal_msg.planning_options.plan_only = False
        goal_msg.planning_options.look_around = False
        goal_msg.planning_options.replan = False

        self.move_group_client.wait_for_server(timeout_sec=5.0) # TODO: Make this into an if statement

        future = self.move_group_client.send_goal_async(goal_msg, feedback_callback=self.feedback_callback)
        future.add_done_callback(self.goal_response_callback)
        return future

    def goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.node.get_logger().info('Goal rejected :(')
            return
        self.node.get_logger().info('Goal accepted :)')
        self._get_result_future = goal_handle.get_result_async()
        self._get_result_future.add_done_callback(self.get_result_callback)

    def get_result_callback(self, future):
        result = future.result().result
        self.trajectory_to_execute = result
        self.node.get_logger().info(str(result))

    def feedback_callback(self, feedback_msg):
        feedback = feedback_msg.feedback
        self.node.get_logger().info('Received feedback: {0}'.format(feedback.state))


    def plan_start_to_end_pose(self, test):
        pass
