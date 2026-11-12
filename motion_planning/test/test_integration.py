# BEGIN_CITATION [2]
from copy import deepcopy
import time
import unittest

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
import launch_testing.markers
from launch_testing_ros.actions import EnableRmwIsolation
from motion_planning.motion_planning_interface import MotionPlanningInterface
from moveit_msgs.msg import CollisionObject
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import ApplyPlanningScene
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from shape_msgs.msg import SolidPrimitive


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    pkg_share = FindPackageShare('motion_planning')

    return LaunchDescription(
        [
            EnableRmwIsolation(),
            IncludeLaunchDescription(
                PathJoinSubstitution([pkg_share, 'pickplace.launch.xml']),
                launch_arguments={'demo': 'true'}.items(),
            ),
            ReadyToTest(),
        ]
    )


class TestMotionPlanning(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('test_motion_planning')

        # Create an executor to process ROS callbacks.
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)

        # Initialize the motion planning interface.
        self.mpi = MotionPlanningInterface(self.node)

        # Wait for the MoveIt action and service servers.
        assert self.mpi.motion_planning.move_group_client.wait_for_server(timeout_sec=30.0), (
            'MoveGroup action server unavailable'
        )

        assert self.mpi.robot_state.fk_client.wait_for_service(timeout_sec=30.0), (
            'Forward kinematics service unavailable'
        )

        assert self.mpi.robot_state.ik_client.wait_for_service(timeout_sec=30.0), (
            'Inverse kinematics service unavailable'
        )

        # Wait for joint state messages.
        start_time = time.monotonic()

        while self.mpi.robot_state.current_joint_states is None:
            self.executor.spin_once(timeout_sec=0.1)

            if time.monotonic() - start_time > 30.0:
                self.fail('Timed out waiting for joint states')

    def tearDown(self):
        self.executor.shutdown()
        self.node.destroy_node()

    def run_async(self, coroutine, timeout=60.0):
        """
        Execute an asynchronous ROS operation while processing callbacks.

        :param coroutine: Asynchronous operation to execute.
        :param timeout: Maximum time to wait for completion.
        :returns: Result of the asynchronous operation.
        """
        task = self.executor.create_task(coroutine)
        start_time = time.monotonic()

        while not task.done():
            self.executor.spin_once(timeout_sec=0.1)

            if time.monotonic() - start_time > timeout:
                self.fail('ROS operation timed out')

        return task.result()

    def test_move_between_poses(self):
        """
        Test planning and executing a motion between two end-effector poses.

        Retrieves the current end-effector pose, offsets its X position,
        and commands the robot to move to the resulting target pose.

        Verifies that MoveIt successfully executes the trajectory and that
        the final end-effector pose is sufficiently close to the target.
        """
        # Retrieve the current end-effector pose.
        current_pose = self.run_async(self.mpi.robot_state.get_ee_pose())

        # Create a target pose slightly offset from the current pose.
        goal_pose = deepcopy(current_pose.pose)
        goal_pose.position.x += 0.03

        # Plan and execute the motion.
        self.mpi.motion_planning.result = None

        self.run_async(self.mpi.motion_planning.plan_to_pose(goal_pose, execute=True))

        # Verify that the motion planning action succeeded.
        result = self.mpi.motion_planning.result
        # print(result)

        self.assertIsNotNone(result, 'No motion planning result received')

        self.assertEqual(
            result.result.error_code.val,
            MoveItErrorCodes.SUCCESS,
            'Motion planning or execution failed',
        )

        # Retrieve the final end-effector pose.
        final_pose = self.run_async(self.mpi.robot_state.get_ee_pose())

        # Calculate the Euclidean position error.
        dx = final_pose.pose.position.x - goal_pose.position.x
        dy = final_pose.pose.position.y - goal_pose.position.y
        dz = final_pose.pose.position.z - goal_pose.position.z

        position_error = (dx**2 + dy**2 + dz**2) ** 0.5

        self.node.get_logger().info(f'Final position error: {position_error:.5f} m')

        self.assertLess(position_error, 0.01, 'Robot did not reach the desired position')

        # Compare orientations using the quaternion dot product.
        q1 = final_pose.pose.orientation
        q2 = goal_pose.orientation

        orientation_dot = abs(q1.x * q2.x + q1.y * q2.y + q1.z * q2.z + q1.w * q2.w)

        self.assertGreater(orientation_dot, 0.999, 'Robot did not reach the desired orientation')

    def test_collision_avoidance(self):
        """
        Test that MoveIt prevents motion into a collision object.

        Creates a box in the planning scene at a target end-effector pose,
        then attempts to plan a trajectory to that pose.

        Verifies that the collision object is added successfully and that
        MoveIt does not produce a successful trajectory to the colliding pose.

        Removes the collision object after the test.
        """
        # Create a client for modifying the planning scene.
        scene_client = self.node.create_client(ApplyPlanningScene, '/apply_planning_scene')

        self.assertTrue(
            scene_client.wait_for_service(timeout_sec=30.0),
            'ApplyPlanningScene service unavailable',
        )

        # Retrieve the current end-effector pose.
        current_pose = self.run_async(self.mpi.robot_state.get_ee_pose())

        # Define a target pose near the current pose.
        goal_pose = deepcopy(current_pose.pose)
        goal_pose.position.x += 0.15

        # Calculate the joint configuration corresponding to the target pose.
        goal_joint_state = self.run_async(self.mpi.robot_state.IK_calculation(goal_pose))

        # Create a collision box centered at the target pose.
        collision_object = CollisionObject()
        collision_object.header.frame_id = 'base'
        collision_object.id = 'test_obstacle'

        box = SolidPrimitive()
        box.type = SolidPrimitive.BOX
        box.dimensions = [0.10, 0.10, 0.10]

        collision_object.primitives.append(box)
        collision_object.primitive_poses.append(deepcopy(goal_pose))
        collision_object.operation = CollisionObject.ADD

        # Add the collision object to the planning scene.
        request = ApplyPlanningScene.Request()
        request.scene.is_diff = True
        request.scene.world.collision_objects.append(collision_object)

        response = self.run_async(scene_client.call_async(request))

        self.assertTrue(response.success, 'Failed to add collision object to planning scene')

        try:
            # Attempt to plan to the colliding joint configuration.
            self.mpi.motion_planning.result = None

            self.run_async(
                self.mpi.motion_planning.plan_start_to_end(goal_joint_state, execute=False)
            )

            result = self.mpi.motion_planning.result

            # Planning should fail because the target pose is in collision.
            self.assertTrue(
                result is None or result.result.error_code.val != MoveItErrorCodes.SUCCESS,
                'MoveIt successfully planned a trajectory into a collision object!',
            )

            self.node.get_logger().info('Successfully verified collision avoidance!')

        finally:
            # Remove the collision object from the planning scene.
            remove_object = CollisionObject()
            remove_object.header.frame_id = 'base'
            remove_object.id = 'test_obstacle'
            remove_object.operation = CollisionObject.REMOVE

            remove_request = ApplyPlanningScene.Request()
            remove_request.scene.is_diff = True
            remove_request.scene.world.collision_objects.append(remove_object)

            remove_response = self.run_async(scene_client.call_async(remove_request))

            self.assertTrue(
                remove_response.success, 'Failed to remove collision object from planning scene'
            )
# END_CITATION