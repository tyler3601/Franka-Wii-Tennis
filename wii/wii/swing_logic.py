import math
import subprocess
import sys
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node, ParameterDescriptor
from wii_interfaces.msg import GameState, SwingType


class SwingLogic(Node):
    """

        Use game state messages from the YOLO node for player logic (swing, serve, skip replay)

        Subscribes
        ----------
        game_state (wii_interfaces/msg/GameState) - The game state

        Publishes
        ---------
        swing (wii_interfaces/msg/SwingType) - The swing type

        Parameters
        ----------
        swing_cd (uint8) - number of frames the robot has to wait before executing another swing
        dolphin_path (string) - path to pipe Dolphin commands to
    `   reset_dist (uint16) - Distance the ball must be for 'swing_cd' frames for the swing to reset
        swing_dist (uint16) - Distance the ball is from player to issue swing command
    """

    def __init__(self) -> None:
        super().__init__('swing_logic')
        self.create_subscription(GameState, '/game_state', self.receive_state, 10)
        self.swing_pub = self.create_publisher(SwingType, '/swing', 10)
        self.ball_vel = (0, 0)
        # prev ball (x, y)
        self.prev_ball = (0, 0)
        self.swing_flag = True
        self.frame_count = 0
        self.declare_parameter(
            'swing_cd',
            value=2,
            descriptor=ParameterDescriptor(
                description='number of frames the robot has to wait before executing another swing'
            ),
        )
        self.declare_parameter(
            'dolphin_path',
            value='~/.var/app/org.DolphinEmu.dolphin-emu/data/dolphin-emu/Pipes/pipe1',
            descriptor=ParameterDescriptor(
                description='path to pipe Dolphin commands to'
            ),
        )
        self.declare_parameter(
            'reset_dist',
            value=800,
            descriptor=ParameterDescriptor(
                description='Minimum distance ball must be after a swing to be ready to swing again'
            ),
        )
        self.declare_parameter(
            'swing_dist',
            value=300,
            descriptor=ParameterDescriptor(
                description='Ball distance threshold to swing'
            ),
        )

    def receive_state(self, game_state):
        """Read game_state frame"""
        swing = SwingType()
        swing.timing, swing.direction = 1, 0  # swing on-time, low to high
        ball = (game_state.ball_x, game_state.ball_y)
        back_player = (game_state.back_player_x, game_state.back_player_y)
        # front_player = (game_state.front_player_x, game_state.front_player_y)
        # # distance from ball to front player
        # dist1 = math.dist(ball, back_player)
        # # distance from ball to back player
        dist2 = math.dist(ball, back_player)
        # Estimate next frame ball position from current and previous frame
        ball_estimate = (
            ball[0] + ball[0] - self.prev_ball[0],
            ball[1] + ball[1] - self.prev_ball[1],
        )
        # dist from back player to estimated next ball position
        dist3 = math.dist(ball_estimate, back_player)
        # Skip the replay if detected by pressing A
        if game_state.server_detected or game_state.replay_detected:
            subprocess.run(
                f'echo "PRESS A" > {self.get_parameter("dolphin_path").get_parameter_value().string_value}',
                shell=True,
            )
            time.sleep(0.01)
            subprocess.run(
                f'echo "RELEASE A" > {self.get_parameter("dolphin_path").get_parameter_value().string_value}',
                shell=True,
            )

        if (
            not game_state.replay_detected
            and dist3
            < self.get_parameter('swing_dist').get_parameter_value().integer_value
            and self.swing_flag
            and (back_player[0] != 0 or back_player[1] != 0)
        ):
            self.frame_count += 1
            if self.frame_count == 2:
                self.get_logger().info('Executing swing! Distance: ' + str(dist2))
                # backhand: ball is to the left of the back player on the screen
                if ball[0] < back_player[0]:
                    swing.hand = 1
                    self.swing_pub.publish(swing)
                # forehand
                else:
                    swing.hand = 0
                    self.swing_pub.publish(swing)
                self.swing_flag = False
                self.frame_count = 0

        # Reset for a swing after two frames when ball is more than 800 away
        if (
            self.swing_flag == False
            and dist2
            > self.get_parameter('reset_dist').get_parameter_value().integer_value
        ):
            self.frame_count += 1
            if (
                self.frame_count
                == self.get_parameter('swing_cd').get_parameter_value().integer_value
            ):
                self.get_logger().info('Can now execute again! Distance: ' + str(dist2))
                self.swing_flag = True
                self.frame_count = 0

        # update prev_ball
        self.prev_ball = ball


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SwingLogic()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
