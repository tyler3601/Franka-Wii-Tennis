import asyncio
import unittest


from geometry_msgs.msg import Pose, Quaternion
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_testing.actions import ReadyToTest
import launch_testing.markers
from launch_testing_ros.actions import EnableRmwIsolation
from motion_planning.motion_planning_interface import MotionPlanningInterface
import pytest
import rclpy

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

class TestIntegration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        """Runs one time, when the testcase is loaded"""
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        """ Runs one time, when testcase is unloaded"""
        rclpy.shutdown()

    def setUp(self):
        """Runs before every test"""
        self.user_node = rclpy.create_node('user_node')
        self.mpi = MotionPlanningInterface(self.user_node)

    def tearDown(self):
        """Runs after every test"""
        # so after every test we destroy the node
        # Is a new node necessary for each test, or could we
        # create the nodes when we setupClass?
        self.user_node.destroy_node()

    def test_pose_movement(self):
        goal_pose = Pose()
        goal_pose.position.x = 0.0
        goal_pose.position.y = 1.0
        goal_pose.position.z = 0.2
        goal_pose.orientation = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)
        asyncio.run(self.mpi.motion_planning.plan_to_pose(goal_pose))

        assert self.mpi.motion_planning.result.error_code