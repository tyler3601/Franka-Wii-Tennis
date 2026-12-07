import math
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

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
    threshold (float32) - the distance threshold between ball and player to swing

    """

    def __init__(self) -> None:
        super().__init__('swing_logic')
        self.create_subscription(GameState, '/game_state', self.receive_state, 10)
        self.swing_pub = self.create_publisher(SwingType, '/swing', 10)
        self.ball_vel = (0, 0)
        self.swing_flag = True
        self.frame_count = 0

    def receive_state(self, game_state):
        """Read game_state frame"""
        swing = SwingType()
        swing.timing, swing.direction = 1, 0  # swing on-time, low to high
        ball = (game_state.ball_x, game_state.ball_y)
        back_player = (game_state.back_player_x, game_state.back_player_y)
        # distance from ball to front player
        # dist1 = math.dist(
        #     (game_state.ball_x, game_state.ball_y),
        #     (game_state.front_player_x, game_state.front_player_x),
        # )
        # distance from ball to back player
        dist2 = math.dist(ball, back_player)
        # Check condition twice in a row

        if dist2 < 300 and self.swing_flag and (back_player[0] != 0 or back_player[1] != 0) and self.swing_flag == True:
            self.frame_count += 1
            if self.frame_count == 2:
                self.get_logger().info("Executing swing! Distance: " + str(dist2))
                # backhand
                if ball[0] < back_player[0]:
                    swing.hand = 1
                    self.swing_pub.publish(swing)
                # forehand
                else:
                    swing.hand = 0
                    self.swing_pub.publish(swing)
                self.swing_flag = False
                self.frame_count = 0

        # Check to see if dist2 > 800 two frames in a row
        if self.swing_flag == False and dist2 > 800:
            self.frame_count += 1
            if self.frame_count == 2:
                self.get_logger().info("Can now execute again! Distance: " + str(dist2))
                self.swing_flag = True
                self.frame_count = 0


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = SwingLogic()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
