from collections import deque
import csv
from datetime import datetime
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
    Use game state messages from the YOLO node for player logic (swing, serve, skip replay).

    Subscribes
    ----------
    game_state (wii_interfaces/msg/GameState) - The game state

    Publishes
    ---------
    swing (wii_interfaces/msg/SwingType) - The swing type

    Parameters
    ----------
    dolphin_path (string) - path to pipe Dolphin commands to
    reset_dist (uint16) - Minimum distance the ball must be after a swing to swing again
    swing_dist (uint16) - Distance the ball is from player to issue swing command
    skip_replay (bool) - Whether to press A to skip the replay after a point
    swing_lock_frames (uint16) - Minimum frames to wait between swings

    """

    def __init__(self) -> None:
        super().__init__('swing_logic')
        self.create_subscription(GameState, '/game_state', self.receive_state, 10)
        self.swing_pub = self.create_publisher(SwingType, '/swing', 10)
        self.ball_vel = (
            0.0,
            0.0,
        )  # average change in (x, y) position of the last 5 balls
        self.prev_balls = deque(maxlen=6)
        self.swing_flag = True
        self.swing_lock_counter = 0
        self.ball_counter = 0  # frames the ball is missing
        self.state = State.SERVE
        # BEGIN_CITATION
        # CSV log of ball velocity, one file per run
        csv_name = 'ball_vels.csv'
        self.csv_file = open(csv_name, 'w', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(['timestamp', 'vel_x', 'vel_y', 'swing'])
        self.get_logger().info(f'Logging ball velocity to {csv_name}')
        # END_CITATION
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
            value=500,
            descriptor=ParameterDescriptor(
                description='Ball distance threshold to swing'
            ),
        )
        self.declare_parameter(
            'skip_replay',
            value=True,
            descriptor=ParameterDescriptor(
                description='Whether to skip the replay after a point'
            )
        )
        self.declare_parameter(
            'swing_lock_frames',
            value=10,
            descriptor=ParameterDescriptor(
                description='Minimum frames to wait between swings'
            )
        )

    def press_a(self):
        """Presses the 'A' button in the Dolphin Emulator."""
        subprocess.run(
            f'echo "PRESS A" > {self.get_parameter("dolphin_path").value}',
            shell=True,
        )
        time.sleep(0.01)
        subprocess.run(
            f'echo "RELEASE A" > {self.get_parameter("dolphin_path").value}',
            shell=True,
        )

    def receive_state(self, game_state):
        """Read game_state frame and decides what actions to make."""
        # Press A if the game is in the replay mode and you want to skip the replays
        if game_state.replay_detected and self.get_parameter('skip_replay').value:
            self.get_logger().debug('Pressing A to serve')
            self.press_a()
            return

        ball = (game_state.ball_x, game_state.ball_y)
        # press A if the ball is not detected for 60 frames in a row
        if ball == (0, 0):
            self.ball_counter += 1
            # clear deque if ball is missing
            if self.ball_counter > 10:
                self.prev_balls.clear()
                self.ball_vel = (0.0, 0.0)
            if self.ball_counter > 60:
                self.ball_counter = 0
                self.swing_flag = True
                self.press_a()
            return
        else:
            self.ball_counter = 0
            self.prev_balls.append(ball)  # add new frame
            if len(self.prev_balls) == self.prev_balls.maxlen:
                self.ball_vel = (
                    (self.prev_balls[-1][0] - self.prev_balls[0][0]) / 5,
                    (self.prev_balls[-1][1] - self.prev_balls[0][1]) / 5,
                )

        swing = SwingType()
        swing.timing, swing.direction = 1, 1  # swing on-time, low to high
        swing.power = 1.0
        back_player = (game_state.back_player_x, game_state.back_player_y)
        if back_player == (0, 0):
            return
        # front_player = (game_state.front_player_x, game_state.front_player_y)
        # # distance from ball to front player
        # dist1 = math.dist(ball, back_player)

        # Euclidean distance from ball to back player in screen pixels
        dist2 = math.dist(ball, back_player)

        # swing if the ball is close enough to the player
        if dist2 < self.get_parameter('swing_dist').value and self.swing_flag:
            # Check if we have a long enough history of frames
            if len(self.prev_balls) == self.prev_balls.maxlen:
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
            self.swing_lock_counter = 0

            self.get_logger().debug(f'Avg Ball Velocity: {self.ball_vel}')
            self.csv_writer.writerow(
                [datetime.now().isoformat(), self.ball_vel[0], self.ball_vel[1], True]
            )
            self.csv_file.flush()
        else:
            self.csv_writer.writerow(
                [datetime.now().isoformat(), self.ball_vel[0], self.ball_vel[1], False]
            )
            self.csv_file.flush()

        # reset swing if ball is far enough away and moving up on the screen
        if (
            not self.swing_flag
            and dist2 > self.get_parameter('reset_dist').value
            and self.ball_vel[1] < 0
            and self.swing_lock_counter > self.get_parameter('swing_lock_frames').value
        ):
            self.swing_flag = True
        self.swing_lock_counter += 1


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SwingLogic()
            try:
                rclpy.spin(node)
            finally:
                node.csv_file.close()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
