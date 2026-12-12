from geometry_msgs.msg import Pose
from moveit_msgs.msg import AttachedCollisionObject
from moveit_msgs.msg import CollisionObject
from moveit_msgs.msg import PlanningScene as PlanningSceneMsg
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive


class PlanningScene:
    """
    Manage collision objects in the MoveIt planning scene.

    Provides methods to add and remove boxes, attach and detach
    collision objects to robot links, and load objects from ROS parameters.

    Planning scene updates are sent asynchronously through the
    ApplyPlanningScene service.
    """

    def __init__(self, node: Node):
        """
        Initialize the planning scene interface.

        Args:
        ----
        node (Node): ROS 2 node used to create the planning scene
                     service client.

        """
        # Attribute of Planning Scene object that stores reference to PickNode
        self.node = node
        # Client Attribute
        self.apply_scene_client = self.node.create_client(
            ApplyPlanningScene, 'apply_planning_scene'
        )

    def add_box(self, name, position, size):
        """
        Add a box-shaped collision object to the planning scene.

        Creates a collision object in the base frame and sends an
        asynchronous request to add it to the MoveIt planning scene.

        Args:
        ----
            name (str): Unique identifier for the collision object.
            position (list[float]): Box center position [x, y, z] in meters.
            size (list[float]): Box dimensions [x, y, z] in meters.

        Returns:
        -------
            Future: Future containing the ApplyPlanningScene service response.

        """
        # create an instance using "CollisionObject" class (our moveit collision object message)
        my_collision_object = CollisionObject()
        my_collision_object.id = name
        my_collision_object.header.frame_id = 'base'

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

        # Flag indicating if this scene is to be interpreted as a diff w.r.t some other scene
        scene = PlanningSceneMsg()
        scene.is_diff = True

        # Place box collison object inside list of world collision objects
        scene.world.collision_objects = [my_collision_object]

        # Create empty service request
        add_box_request = ApplyPlanningScene.Request()
        add_box_request.scene = scene

        # Send request and create future to hold response
        future = self.apply_scene_client.call_async(add_box_request)

        return future

    def remove_box(self, name):
        """
        Remove a collision object from the planning scene.

        Sends an asynchronous request to remove the object identified
        by its name.

        Args:
        ----
            name (str): Identifier of the collision object to remove.

        Returns:
        -------
            Future: Future containing the ApplyPlanningScene service response.

        """
        # create an instance using "CollisionObject" class (our moveit collision object message)
        my_collision_object = CollisionObject()
        my_collision_object.id = name
        my_collision_object.header.frame_id = 'base'

        my_collision_object.operation = CollisionObject.REMOVE

        scene = PlanningSceneMsg()
        scene.is_diff = True
        scene.world.collision_objects = [my_collision_object]

        # Create empty service request
        remove_box_request = ApplyPlanningScene.Request()
        remove_box_request.scene = scene

        # Send request and create future to hold response
        future = self.apply_scene_client.call_async(remove_box_request)

        return future

    def attach_object(self, name, link_name):
        """
        Attach a collision object to a robot link.

        Sends an asynchronous planning scene update to attach the
        specified object to a robot link and allow contact with that link.

        Args:
        ----
            name (str): Identifier of the collision object to attach.
            link_name (str): Name of the robot link receiving the object.

        Returns:
        -------
            Future: Future containing the ApplyPlanningScene service response.

        """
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

    def detach_object(self, name, link_name):
        """
        Detach a collision object from a robot link.

        Sends an asynchronous planning scene update to remove the
        specified object from the robot's attached collision objects.

        Args:
        ----
            name (str): Identifier of the collision object to detach.
            link_name (str): Name of the robot link holding the object.

        Returns:
        -------
            Future: Future containing the ApplyPlanningScene service response.

        """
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
        """
        Load box collision objects from ROS 2 parameters.

        Reads the box_names parameter and retrieves the position and size
        of each box. Adds each box to the planning scene asynchronously.

        Expected parameters
        -------------------
            box_names: List of collision object names.
            <name>.position: Box center position [x, y, z].
            <name>.size: Box dimensions [x, y, z].

        Returns
        -------
            list[Future]: Futures for the individual ApplyPlanningScene
                service requests.

        """
        box_names = self.node.get_parameter('box_names').value
        futures = []
        for name in box_names:
            position = self.node.get_parameter(f'{name}.position').value
            size = self.node.get_parameter(f'{name}.size').value
            future = self.add_box(name, position, size)
            futures.append(future)
        return futures
