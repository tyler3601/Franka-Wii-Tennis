import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from moveit_msgs.action import MoveGroup
from moveit_msgs.srv import GetPlanningScene
from moveit_msgs.msg import PlanningSceneComponents
from sensor_msgs.msg import JointState


class MotionPlanning:
    def __init__(self, node: Node):
        self.node = node
        self.node.move_group_client = ActionClient(self.node, MoveGroup, 'move_group')

        # Create a service client to get the planning scene
        self.cbgroup = MutuallyExclusiveCallbackGroup()
        self.node.planning_scene_client = self.node.create_client(GetPlanningScene, 
                                                                  '/get_planning_scene', callback_group=self.cbgroup)
        
    def plan_start_to_end(self, goal_joint_config, start_joint_config=None):
        # goal_joint_config and start_joint_config are messages of type JointState
        if start_joint_config is None:
            req = GetPlanningScene.Request()
        #     self.node.get_logger().info(str(self.node.planning_scene_client.call(req).scene))
        else:
            # Call the move_group action
            self.node.move_group_client.wait_for_server()
            goal_msg = MoveGroup.Goal()
            return self.node.move_group_client.send_goal_async(goal_msg)
            


    def plan_start_to_end_pose(self, test):
        pass
