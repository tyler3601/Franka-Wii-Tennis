import rclpy
from rclpy.node import Node
from moveit_msgs.srv import ApplyPlanningScene
from moveit_msgs.msg import CollisionObject
from shape_msgs.msg import SolidPrimitive
from geometry_msgs import Pose


class PlanningScene:
    def __init__(self, node: Node):

        # Attribute of Planning Scene object that stores reference to PickNode
        self.node = node
        # Client Attribute 
        self.apply_scene_client = self.node.create_client(ApplyPlanningScene, 'apply_planning_scene')

    def add_box(self, name, position, size):
        # create an instance using "CollisionObject" class (message object)
        my_collision_object = CollisionObject()
        my_collision_object.id = name
        my_collision_object.header._frame_id = "?"

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = size

        pose = Pose()


        