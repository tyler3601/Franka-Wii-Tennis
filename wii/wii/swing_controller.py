import copy
import sys

from motion_planning.motion_planning_interface import MotionPlanningInterface
from moveit_msgs.msg import MoveItErrorCodes
import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from wii_interfaces.msg import SwingType

JOINT_NAMES = ['fer_joint1', 'fer_joint2', 'fer_joint3', 'fer_joint4',
               'fer_joint5', 'fer_joint6', 'fer_joint7']
READY_POSITION = [0.0, -0.7853981633974483, 0.0, -2.356194490192345,
                  0.0, 1.5707963267948966, 0.7853981633974483]
DIRECTION_TEXT = {0: 'Low to High', 1: 'Flat', 2: 'High to Low'}
HAND_TEXT = {0: 'Forehand', 1: 'Backhand'}


def make_joint_state(positions):
    """Build a JointState for the fer arm from a list of 7 joint positions."""
    joint_state = JointState()
    joint_state.name = list(JOINT_NAMES)
    joint_state.position = list(positions)
    return joint_state


def swing_position(direction, hand):
    """Return the 7 joint positions at the end of a swing."""
    if direction == 0:  # Low to High
        joint4 = -2.0071319490192345
        joint5 = 0.523599
    elif direction == 2:  # High to Low
        joint4 = -2.70526
        joint5 = 0.523599
    else:  # Flat
        joint4 = -2.356194490192345
        joint5 = 0.0

    if hand == 0:  # Forehand
        joint1 = 0.7853981633974483
        joint7 = 0.0
    else:  # Backhand
        joint1 = -0.7853981633974483
        joint5 = joint5 * -1
        joint7 = 1.5708

    return [joint1, -0.7853981633974483, 0.0, joint4, joint5, 1.5707963267948966, joint7]


class SwingController(Node):
    """
    Execute swing commands on the Franka arm using trajectories planned at startup.

    Every swing (ready -> swing pose) and its return (swing pose -> ready) is
    planned once when the node starts. Swing commands then execute the stored
    trajectories directly, skipping planning, so every swing follows the same
    path with no planning delay.

    Subscribes
    ----------
    swing (wii_interfaces/msg/SwingType) - The swing to execute

    Parameters
    ----------
    scaling_factor (double) - Unused, kept for compatibility

    """

    def __init__(self):
        super().__init__('swing_controller')
        self.mpi = MotionPlanningInterface(self)
        # Constants
        self.scaling_factor = self.declare_parameter('scaling_factor', 0.9).value

        # BEGIN_CITATION [3]
        # (direction, hand) -> {'swing': RobotTrajectory, 'return': RobotTrajectory}
        self.plans = {}
        self.plans_ready = False
        self.planning_started = False
        self.busy = False

        # Reentrant so swing commands that arrive mid-swing are received
        # (and dropped by the busy flag) instead of queueing up and running late.
        self.sub = self.create_subscription(
            SwingType, 'swing', self.receive_command, 1,
            callback_group=ReentrantCallbackGroup()
        )
        # Retries every second until the MoveIt servers are up, then plans once.
        self.plan_timer = self.create_timer(1.0, self.build_plans)
        # END_CITATION

    # BEGIN_CITATION [3]
    def servers_ready(self):
        """Check that the MoveIt action servers used for planning are available."""
        mp = self.mpi.motion_planning
        return (mp.move_group_client.server_is_ready()
                and mp.trajectory_client.server_is_ready())

    async def plan_trajectory(self, start, goal):
        """
        Plan from start to goal without executing it.

        :returns: The planned RobotTrajectory, or None if planning failed.
        """
        mp = self.mpi.motion_planning
        # Reset so a failed request is not mistaken for the previous plan
        mp.trajectory_to_execute = None
        mp.result = None
        await mp.plan_start_to_end(
            make_joint_state(goal), start_joint_config=make_joint_state(start),
            execute=False, group='fer_arm'
        )
        trajectory = mp.trajectory_to_execute
        mp.trajectory_to_execute = None
        if (mp.result is None
                or mp.result.result.error_code.val != MoveItErrorCodes.SUCCESS
                or trajectory is None
                or len(trajectory.joint_trajectory.points) == 0):
            return None
        return trajectory

    async def build_plans(self):
        """Move to the ready pose, then plan and store every swing and return."""
        if self.planning_started:
            return
        if not self.servers_ready():
            self.get_logger().info('Waiting for MoveIt servers...', once=True)
            return
        self.planning_started = True
        self.plan_timer.cancel()

        # The stored trajectories start at ready, so the arm has to be there first
        self.get_logger().info('Moving to ready position')
        await self.mpi.motion_planning.plan_start_to_end(
            make_joint_state(READY_POSITION), execute=True, group='fer_arm'
        )

        for direction in DIRECTION_TEXT:
            for hand in HAND_TEXT:
                name = f'{HAND_TEXT[hand]} {DIRECTION_TEXT[direction]}'
                target = swing_position(direction, hand)
                swing_trajectory = await self.plan_trajectory(READY_POSITION, target)
                return_trajectory = await self.plan_trajectory(target, READY_POSITION)
                if swing_trajectory is None or return_trajectory is None:
                    self.get_logger().error(f'Failed to plan {name}, it will be planned live')
                    continue
                self.plans[(direction, hand)] = {
                    'swing': swing_trajectory,
                    'return': return_trajectory,
                }
                self.get_logger().info(f'Planned {name}')

        self.plans_ready = True
        self.get_logger().info(f'Ready to swing ({len(self.plans)}/6 swings planned)')

    def scale_trajectory(self, trajectory, power):
        """
        Slow a trajectory down by stretching its timing.

        Trajectories are planned at full speed, so power = 1.0 returns them
        unchanged and power = 0.5 takes twice as long.
        """
        if power <= 0.0 or power >= 1.0:
            return trajectory
        power = max(power, 0.1)
        scaled = copy.deepcopy(trajectory)
        for point in scaled.joint_trajectory.points:
            nanoseconds = point.time_from_start.sec * 10**9 + point.time_from_start.nanosec
            nanoseconds = int(nanoseconds / power)
            point.time_from_start.sec = nanoseconds // 10**9
            point.time_from_start.nanosec = nanoseconds % 10**9
            point.velocities = [v * power for v in point.velocities]
            point.accelerations = [a * power ** 2 for a in point.accelerations]
        return scaled

    async def execute_trajectory(self, trajectory):
        """
        Execute a stored trajectory.

        :returns: True if MoveIt reports the trajectory executed successfully.
        """
        mp = self.mpi.motion_planning
        mp.result = None
        mp.trajectory_to_execute = trajectory
        await mp.execute_saved_plan()
        mp.trajectory_to_execute = None
        return (mp.result is not None
                and mp.result.result.error_code.val == MoveItErrorCodes.SUCCESS)

    async def return_to_ready(self):
        """Plan and execute a move back to the ready pose (recovery path)."""
        self.get_logger().info('Returning to ready position')
        await self.mpi.motion_planning.plan_start_to_end(
            make_joint_state(READY_POSITION), execute=True, group='fer_arm'
        )

    async def swing(self, timing, direction, hand, power):
        """Execute a swing and return to ready, using the stored plans if available."""
        direction = direction if direction in DIRECTION_TEXT else 1
        hand = 0 if hand == 0 else 1
        self.get_logger().info(
            f'Executing {HAND_TEXT[hand]} swing with '
            f'{DIRECTION_TEXT[direction]} direction and power {power}'
        )

        plan = self.plans.get((direction, hand))
        if plan is None:
            # No stored plan, fall back to planning live
            await self.mpi.motion_planning.plan_start_to_end(
                make_joint_state(swing_position(direction, hand)),
                execute=True, group='fer_arm'
            )
            await self.return_to_ready()
            return

        if not await self.execute_trajectory(self.scale_trajectory(plan['swing'], power)):
            # The arm may have stopped partway, so the stored return won't start
            # where the arm is. Plan a fresh move back instead.
            self.get_logger().error('Swing execution failed, replanning to ready')
            await self.return_to_ready()
            return

        if not await self.execute_trajectory(self.scale_trajectory(plan['return'], power)):
            self.get_logger().error('Return execution failed, replanning to ready')
            await self.return_to_ready()

    async def receive_command(self, msg):
        """Run a swing unless the arm is still planning or already swinging."""
        if not self.plans_ready:
            self.get_logger().warn('Swing ignored: still planning swings')
            return
        if self.busy:
            self.get_logger().debug('Swing ignored: already swinging')
            return
        self.busy = True
        try:
            await self.swing(msg.timing, msg.direction, msg.hand, msg.power)
        finally:
            self.busy = False
    # END_CITATION


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SwingController()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
