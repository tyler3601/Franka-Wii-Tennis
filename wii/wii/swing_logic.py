from collections import deque
from enum import auto, Enum
import math
import subprocess
import sys
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node, ParameterDescriptor

from wii_interfaces.msg import GameState, SwingType


class State(Enum):
    SERVE = auto()
    PLAY = auto()
    REPLAY = auto()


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
    `   reset_dist (uint16) - Distance the ball must be for 'swing_cd'
                              frames for the swing to reset
        swing_dist (uint16) - Distance the ball is from player to issue swing command
    """

    def __init__(self) -> None:
        super().__init__('swing_logic')
        self.create_subscription(GameState, '/game_state', self.receive_state, 10)
        self.swing_pub = self.create_publisher(SwingType, '/swing', 10)
        self.ball_vel = [0.0, 0.0]
        self.prev_balls = deque()
        self.swing_flag = True
        self.missing_count = 0  # frames the ball is missing
        self.ball_counter = 0
        self.state = State.SERVE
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
            value=500,
            descriptor=ParameterDescriptor(
                description='Minimum distance ball must be after swing to be ready to swing again'
            ),
        )
        self.declare_parameter(
            'swing_dist',
            value=300,
            descriptor=ParameterDescriptor(
                description='Ball distance threshold to swing'
            ),
        )

        self.swing_dist = self.get_parameter('swing_dist').value

    def press_a(self):
        """Presses the 'A' button in the Dolphin Emulator"""
        subprocess.run(
            f'echo "PRESS A" > '
            f'{self.get_parameter("dolphin_path").get_parameter_value().string_value}',
            shell=True,
        )
        time.sleep(0.01)
        subprocess.run(
            f'echo "RELEASE A" > '
            f'{self.get_parameter("dolphin_path").get_parameter_value().string_value}',
            shell=True,
        )

    def receive_state(self, game_state):
        """Read game_state frame and decides what actions to make"""
        # Press A if the game is in the replay mode
        if game_state.replay_detected:
            self.press_a()
            return

        ball = (game_state.ball_x, game_state.ball_y)
        # press A if the ball is not detected for 30 frames in a row
        if ball != (0, 0):
            self.ball_counter += 1
            if self.ball_counter > 30:
                self.ball_counter = 0
                self.press_a()
        else:
            self.ball_counter = 0

        swing = SwingType()
        swing.timing, swing.direction = 1, 1  # swing on-time, low to high
        swing.power = 1.0
        back_player = (game_state.back_player_x, game_state.back_player_y)

        # front_player = (game_state.front_player_x, game_state.front_player_y)
        # # distance from ball to front player
        # dist1 = math.dist(ball, back_player)

        # distance from ball to back player
        dist2 = math.dist(ball, back_player)

        if ball != (0, 0):  # If the ball is detected, then store it's current location
            if len(self.prev_balls) < 5:
                self.prev_balls.append(ball)
            else:  # If we have previously already stored 5 frames, pop the oldest,  add a new one
                self.prev_balls.popleft()  # Remove the oldest frame
                self.prev_balls.append(ball)  # add new frame
                self.ball_vel[1] = (
                    (self.prev_balls[4][1] - self.prev_balls[3][1])
                    + (self.prev_balls[3][1] - self.prev_balls[2][1])
                    + (self.prev_balls[2][1] - self.prev_balls[1][1])
                    + (self.prev_balls[1][1] - self.prev_balls[0][1])
                ) / 4
                self.get_logger().info(f'Ball Velocity: {self.ball_vel[1]}')
                if self.ball_vel[1] > 50.0:
                    self.swing_dist = 400
                if self.ball_vel[1] > 100.0:
                    self.swing_dist = 500
        else:
            self.missing_count += 1

        if ball != (0, 0) and back_player != (0, 0) and not game_state.replay_detected:
            if dist2 < self.swing_dist and self.swing_flag:
                # Check if we have a long enough history of frames
                if len(self.prev_balls) == 5:
                    slope, intercept = np.polyfit(
                        [b[0] for b in self.prev_balls],
                        [b[1] for b in self.prev_balls],
                        1,
                    )
                    y_coord = back_player[1]
                    # Find the projected position of the ball at the player's y position
                    predicted_x = (y_coord - intercept) / slope
                    actual_x = back_player[0]

                    if predicted_x < actual_x:
                        swing.hand = 1
                        self.swing_pub.publish(swing)
                    else:
                        swing.hand = 0
                        self.swing_pub.publish(swing)

                else:
                    # backhand
                    if ball[0] < back_player[0]:
                        swing.hand = 1
                        self.swing_pub.publish(swing)
                    # forehand
                    else:
                        swing.hand = 0
                        self.swing_pub.publish(swing)
                self.swing_flag = False
                self.previous_5_frames = []
                self.swing_dist = 300

            if (
                self.swing_flag is False
                and dist2 > self.get_parameter('reset_dist').value
            ):
                self.swing_flag = True
                self.missing_count = 0

        if self.missing_count == 100:  # Soft lock prevention
            self.swing_flag = True
            self.missing_count = 0


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SwingLogic()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
