import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.node import Node
from sensor_msgs.msg import JointState
from moveit_msgs.srv import GetPositionFK, GetPositionIK, GetPlanningScene

class RobotState:
    def __init__(self, node: Node):
        self.node = node
        self.current_joint_states = None
        self.callback_group = MutuallyExclusiveCallbackGroup()

        # SUBSCRIBERS
        self.joint_state_subscriber = self.node.create_subscription(JointState,
                                                             '/joint_states',
                                                             self.joint_state_callback,
                                                             10, callback_group=self.callback_group)
        # CLIENTS
        self.ik_client = self.node.create_client(GetPositionIK,
                                            '/compute_ik',
                                            callback_group=self.callback_group)
        self.fk_client = self.node.create_client(GetPositionFK,
                                            '/compute_fk',
                                            callback_group=self.callback_group)
        self.gps_client = self.node.create_client(GetPlanningScene, '/get_planning_scene', callback_group=self.callback_group)

    async def get_robot_state(self):
        request = GetPlanningScene.Request()
        response = await self.gps_client.call_async(request)
        return response.scene.robot_state

    async def joint_state_callback(self, msg):
        self.current_joint_states = msg

    async def get_ee_pose(self):
        return await self.FK_calculation()

    async def FK_calculation(self, joint_states=None):
        if joint_states is None:
            joint_states = self.current_joint_states

        request = GetPositionFK.Request()
        request.header.frame_id = "fer_link0"
        request.fk_link_names = ["fer_hand"]
        request.robot_state.joint_state = joint_states
        response = await self.fk_client.call_async(request)
        if response.error_code.val == 1: # Success
            pose = response.pose_stamped[0]
            return pose
        else:
            print("Error: Failed to calculate FK")
            return response

    async def IK_calculation(self, pose=None):
        # time.sleep(0.5)
        if pose is None:
            pose = await self.get_ee_pose()

        request = GetPositionIK.Request()
        request.ik_request.group_name = 'fer_arm'
        request.ik_request.ik_link_name = 'fer_hand'
        request.ik_request.robot_state.joint_state = self.current_joint_states
        request.ik_request.pose_stamped.pose = pose

        response = await self.ik_client.call_async(request)

        if response.error_code.val == 1: # Success
            return response.solution.joint_state
        else:
            print("IK Calculation Error")
            return response
