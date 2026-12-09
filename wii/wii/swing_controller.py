import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import JointState
from std_srvs.srv import Empty
from wii_interfaces.msg import SwingType
from rclpy.executors import ExternalShutdownException

from motion_planning.motion_planning_interface import MotionPlanningInterface

class SwingController(Node):
    def __init__(self):
        super().__init__("swing_controller")
        self.mpi = MotionPlanningInterface(self)

        self.joint1_rest = 0.0
        self.joint2_rest = -0.7853981633974483
        self.joint3_rest = 0.0
        self.joint4_rest = -2.356194490192345
        self.joint5_rest = 0.0
        self.joint6_rest = 1.5707963267948966
        self.joint7_rest = 0.7853981633974483

        # Constants
        self.scaling_factor = self.declare_parameter("scaling_factor", 0.9).value

        self.sub = self.create_subscription(SwingType, 'swing', self.receive_command, 0)

    async def return_to_ready(self, power=0.9):
        self.get_logger().info("Returning to ready position")
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        #goal_joint_state.position = [0.0, -0.7853981633974483, 0.0, -2.356194490192345,
        #                             0.0, 1.5707963267948966, 0.7853981633974483]
        goal_joint_state.position = [self.joint1_rest, self.joint2_rest, self.joint3_rest, self.joint4_rest,
                                     self.joint5_rest, self.joint6_rest, self.joint7_rest]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=power
        )

    async def swing(self, timing, direction, hand, power=0.9):
        # Forehand
        if hand == 0:
            joint1 = 0.523
            joint2 = -0.523
            joint3 = 0.262
            joint4 = -2.181
            joint5 = 0.785
            joint6 = 1.04
            joint7 = -0.523
            hand_text = "Forehand"
        # Backhand
        else:
            joint1 = -0.523
            joint2 = -0.523
            joint3 = -0.262
            joint4 = -2.181
            joint5 = -0.785
            joint6 = 1.04
            joint7 = 2.09
            hand_text = "Backhand"
        if direction == 0:  # Low to High
            joint4 = -1.5707963267948966
            direction_text = "Low to High"
        elif direction == 2:  # High to Low
            joint4 = -2.5307
            direction_text = "High to Low"
        else:
            direction_text = "Flat"
        
        self.get_logger().info(f"Executing {hand_text} swing with {direction_text} direction and power {power}")
        goal_joint_state = JointState()
        goal_joint_state.name = ['fer_joint1', 'fer_joint2', 'fer_joint3','fer_joint4',
                                 'fer_joint5', 'fer_joint6', 'fer_joint7']
        goal_joint_state.position = [joint1, joint2, joint3, joint4, joint5, joint6, joint7]
        await self.mpi.motion_planning.plan_start_to_end(
            goal_joint_state, execute=True, group='fer_arm', scaling_factor=power
        )
        await self.return_to_ready(power)
    
    async def receive_command(self, msg):
        self.get_logger().info("Received swing command")
        await self.swing(msg.timing, msg.direction, msg.hand, msg.power)

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SwingController()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
