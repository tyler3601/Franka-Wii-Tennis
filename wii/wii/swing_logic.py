import math
import subprocess
import sys
import time
from enum import Enum, auto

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
                description='Minimum distance ball must be after a swing to be ready to swing again'
            ),
        )
        self.declare_parameter(
            'swing_dist',
            value=500,
            descriptor=ParameterDescriptor(
                description='Ball distance threshold to swing'
            ),
        )

        self.previous_5_frames = []

    def press_a(self):
        subprocess.run(
            f'echo "PRESS A" > {self.get_parameter("dolphin_path").get_parameter_value().string_value}',
            shell=True,
        )
        time.sleep(0.01)
        subprocess.run(
            f'echo "RELEASE A" > {self.get_parameter("dolphin_path").get_parameter_value().string_value}',
            shell=True,
        )

    def receive_state(self, game_state):
        """Read game_state frame"""
        if game_state.replay_detected:
            self.press_a()
        ball = (game_state.ball_x, game_state.ball_y)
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
        # # distance from ball to back player
        dist2 = math.dist(ball, back_player)

        ball_estimate = (
            ball[0] + ball[0] - self.prev_ball[0],
            ball[1] + ball[1] - self.prev_ball[1],
        )
        # dist from back player to estimated next ball position
        dist3 = math.dist(ball_estimate, back_player)
        # Skip the replay if detected by pressing A

        if ball == (0, 0):
            self.frame_count += 1

        if ball != (0, 0):  # If the ball is detected, then store it's current location
            if len(self.previous_5_frames) < 5:
                self.previous_5_frames.append(ball)
            else:  # If we have previously already stored 5 frames, pop the oldest one and add a new one
                self.previous_5_frames.pop(0)  # Remove the oldest frame
                self.previous_5_frames.append(ball)

        if ball != (0, 0) and back_player != (0, 0) and not game_state.replay_detected:
            if dist2 < self.get_parameter('swing_dist').value and self.swing_flag:
                # Check if we have a long enough history of frames
                if len(self.previous_5_frames) == 5:
                    slope, intercept = np.polyfit(
                        [b[0] for b in self.previous_5_frames],
                        [b[1] for b in self.previous_5_frames],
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

            if (
                self.swing_flag == False
                and dist2 > self.get_parameter('reset_dist').value
            ):
                self.swing_flag = True
                self.frame_count = 0

        if self.frame_count == 150:  # Soft lock prevention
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
