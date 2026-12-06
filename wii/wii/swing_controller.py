import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty

from motion_planning.motion_planning_interface import MotionPlanningInterface

class SwingController(Node):
    def __init__(self):
        super().__init__("swing_controller")
        self.mpi = MotionPlanningInterface(self)
        self._swing_forehand = self.create_service(Empty, 'swing_forehand', self.swing_forehand_callback)
        self._swing_backhand = self.create_service(Empty, 'swing_backhand', self.swing_backhand_callback)
        self._flick_up = self.create_service(Empty, 'flick_up', self.flick_up_callback)
        #self.sub = self.create_subscription(String, '/swing_command', self.receive_command, 10)
    async def swing_forehand_callback(self, request, response):
        self.get_logger().info("Executing forehand swing")
        # Move the robot to the forwhand swing position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [-0.7853981633974483, -0.7853981633974483, 0.0, -2.356194490192345,
                                     0.0, 1.5707963267948966, 0.7853981633974483]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm'
        )
        # Swing it into the default resting position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [0.0, -0.7853981633974483, 0.0, -2.356194490192345,
                                     0.0, 1.5707963267948966, 0.7853981633974483]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm'
        )
        return response

    async def swing_backhand_callback(self, request, response):
        self.get_logger().info("Executing backhand swing")
        # Move the robot to the backhand swing position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [0.7853981633974483, -0.7853981633974483, 0.0, -2.356194490192345,
                                     0.0, 1.5707963267948966, 0.7853981633974483]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm'
        )
        # Swing it into the default resting position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [0.0, -0.7853981633974483, 0.0, -2.356194490192345,
                                     0.0, 1.5707963267948966, 0.7853981633974483]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm'
        )
        return response

    async def flick_up_callback(self, request, response):
        self.get_logger().info("Executing flick up")
        # Move the robot to the flick up position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [0.0, -0.7853981633974483, 0.0, -2.356194490192345,
                                     0.0, 3.141592653589793, 0.7853981633974483]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm'
        )
        # Swing it into the default resting position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [0.0, -1.5707963267948966, 0.0, -2.356194490192345,
                                     0.0, 1.5707963267948966, 0.7853981633974483]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm'
        )
        return response

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SwingController()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
