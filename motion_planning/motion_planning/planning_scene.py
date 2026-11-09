import rclpy
from rclpy.node import Node
from moveit_msgs.srv import ApplyPlanningScene
from moveit_msgs.msg import CollisionObject
from moveit_msgs.msg import AttachedCollisionObject
from moveit_msgs.msg import PlanningScene as PlanningSceneMsg
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose


class PlanningScene:
    def __init__(self, node: Node):

        # Attribute of Planning Scene object that stores reference to PickNode
        self.node = node
        # Client Attribute 
        self.apply_scene_client = self.node.create_client(ApplyPlanningScene, 'apply_planning_scene')

    def add_box(self, name, position, size):
        # create an instance using "CollisionObject" class (our moveit collision object message)
        my_collision_object = CollisionObject()
        my_collision_object.id = name
        my_collision_object.header._frame_id = "base"

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = size

        pose = Pose()
        pose.position.x = position[0]
        pose.position.y = position[1]
        pose.position.z = position[2]

        # Identity quaternion (No Rotation)
        pose.orientation.w = 1.0

        my_collision_object.primitives = [box]
        my_collision_object.primitive_poses = [pose]

        my_collision_object.operation = CollisionObject.ADD

        # Flag indicating whether this scene is to be interpreted as a diff with respect to some other scene
        scene = PlanningSceneMsg()
        scene.is_diff = True

        # Place box collison object inside list of world collision objects 
        scene.world.collision_objects = [my_collision_object]

        # Create empty service request
        add_box_request = ApplyPlanningScene.Request()
        add_box_request.scene = scene 

        #Send request and create future to hold response 
        future = self.apply_scene_client.call_async(add_box_request)

        return future

    def remove_box(self, name):
        # create an instance using "CollisionObject" class (our moveit collision object message)
        my_collision_object = CollisionObject()
        my_collision_object.id = name
        my_collision_object.header.frame_id = "base"

        my_collision_object.operation = CollisionObject.REMOVE

        scene = PlanningSceneMsg()
        scene.is_diff = True
        scene.world.collision_objects = [my_collision_object]

        # Create empty service request
        remove_box_request = ApplyPlanningScene.Request()
        remove_box_request.scene = scene 

        #Send request and create future to hold response 
        future = self.apply_scene_client.call_async(remove_box_request)

        return future 


    def attach_object(self,name, link_name):
        my_attached_object = AttachedCollisionObject()
        my_attached_object.object.id = name
        my_attached_object.link_name = link_name
        my_attached_object.object.operation = CollisionObject.ADD
        my_attached_object.touch_links = [link_name]

        scene = PlanningSceneMsg()
        scene.is_diff = True
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [my_attached_object]

        attach_object_request = ApplyPlanningScene.Request()
        attach_object_request.scene = scene

        future = self.apply_scene_client.call_async(attach_object_request)
        return future

    def detach_object(self,name, link_name):
            my_attached_object = AttachedCollisionObject()
            my_attached_object.object.id = name
            my_attached_object.link_name = link_name
            my_attached_object.object.operation = CollisionObject.REMOVE
            my_attached_object.touch_links = [link_name]
    
            scene = PlanningSceneMsg()
            scene.is_diff = True
            scene.robot_state.is_diff = True
            scene.robot_state.attached_collision_objects = [my_attached_object]
    
            attach_object_request = ApplyPlanningScene.Request()
            attach_object_request.scene = scene
    
            future = self.apply_scene_client.call_async(attach_object_request)
            return future


    def load_from_parameters(self):
        box_names = self.node.get_parameter("box_names").value
        futures = []
        for name in box_names:
            position = self.node.get_parameter(f"{name}.position").value
            size = self.node.get_parameter(f"{name}.size").value
            future = self.add_box(name, position, size)
            futures.append(future)
        return futures










        