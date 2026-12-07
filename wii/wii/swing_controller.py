import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty
from wii_interfaces.msg import SwingType

from motion_planning.motion_planning_interface import MotionPlanningInterface

class SwingController(Node):
    def __init__(self):
        super().__init__("swing_controller")
        self.mpi = MotionPlanningInterface(self)
        # Constants
        self.scaling_factor = self.declare_parameter("scaling_factor", 0.9).value

        # Services
        self._swing_forehand_flat = self.create_service(Empty, 'swing_forehand_flat', self.swing_forehand_flat_callback)
        self._swing_backhand_flat = self.create_service(Empty, 'swing_backhand_flat', self.swing_backhand_flat_callback)
        self._l2h_forehand = self.create_service(Empty, 'l2h_forehand', self.l2h_forehand_callback)
        self._l2h_backhand = self.create_service(Empty, 'l2h_backhand', self.l2h_backhand_callback)
        self._h2l_forehand = self.create_service(Empty, 'h2l_forehand', self.h2l_forehand_callback)
        self._h2l_backhand = self.create_service(Empty, 'h2l_backhand', self.h2l_backhand_callback)
        self.sub = self.create_subscription(SwingType, 'swing', self.receive_command, 10)

    async def return_to_ready(self, power=0.8):
        self.get_logger().info("Returning to ready position")
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [0.0, -0.7853981633974483, 0.0, -2.356194490192345,
                                     0.0, 1.5707963267948966, 0.7853981633974483]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=power
        )

    async def swing_backhand_flat_callback(self, request, response):
        self.get_logger().info("Executing backhand swing")
        # Move the robot to the backhand swing position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [-0.7853981633974483, -0.7853981633974483, 0.0, -2.356194490192345,
                                     0.0, 1.5707963267948966, 1.5708]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=self.scaling_factor
        )
        await self.return_to_ready()
        return response

    async def swing_forehand_flat_callback(self, request, response):
        self.get_logger().info("Executing forehand swing")
        # Move the robot to the forehand swing position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [0.7853981633974483, -0.7853981633974483, 0.0, -2.356194490192345,
                                     0.0, 1.5707963267948966, 0.7853981633974483]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=self.scaling_factor
        )
        await self.return_to_ready()
        return response

    async def l2h_forehand_callback(self, request, response):
        self.get_logger().info("Executing forehand swing")
        # Move the robot to the forehand swing position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [0.7853981633974483, -0.7853981633974483, 0.0, -2.0071319490192345,
                                     0.523599, 1.5707963267948966, 0.0]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=self.scaling_factor
        )
        await self.return_to_ready()
        return response
    
    async def l2h_backhand_callback(self, request, response):
        self.get_logger().info("Executing backhand swing")
        # Move the robot to the backhand swing position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [-0.7853981633974483, -0.7853981633974483, 0.0, -2.0071319490192345,
                                     -0.523599, 1.5707963267948966, 0]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=self.scaling_factor
        )
        await self.return_to_ready()
        return response
    
    async def h2l_forehand_callback(self, request, response):
        self.get_logger().info("Executing forehand swing")
        # Move the robot to the forehand swing position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [0.7853981633974483, -0.7853981633974483, 0.0, -2.70526,
                                     0.523599, 1.5707963267948966, 0.0]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=self.scaling_factor
        )
        await self.return_to_ready()
        return response

    async def h2l_backhand_callback(self, request, response):
        self.get_logger().info("Executing backhand swing")
        # Move the robot to the backhand swing position
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [-0.7853981633974483, -0.7853981633974483, 0.0, -2.70526,
                                     -0.523599, 1.5707963267948966, 0]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=self.scaling_factor
        )
        await self.return_to_ready()
        return response

    async def swing(self, timing, direction, power, hand):
        if direction == 0:  # Low to High
            joint4 = -2.0071319490192345
            joint5 = 0.523599
            direction_text = "Low to High"
        elif direction == 2:  # High to Low
            joint4 = -2.70526
            joint5 = 0.523599
            direction_text = "High to Low"
        else: # Flat
            joint4 = -2.356194490192345
            joint5 = 0.0
            direction_text = "Flat"

        # Forehand
        if hand == 0:
            joint1 = 0.7853981633974483
            joint7 = 0.0
            hand_text = "Forehand"
        # Backhand
        else:
            joint1 = -0.7853981633974483
            joint5 = joint5 * -1
            joint7 = 1.5708
            hand_text = "Backhand"
        
        self.get_logger().info(f"Executing {hand_text} swing with {direction_text} direction and power {power}")
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [joint1, -0.7853981633974483, 0.0, joint4, joint5, 1.5707963267948966, joint7]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=power
        )
        await self.return_to_ready()
    
    async def receive_command(self, msg):
        self.get_logger().info("Received swing command")
        await self.swing(msg.timing, msg.direction, msg.power, msg.hand)

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SwingController()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
