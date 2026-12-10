from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image
from ultralytics import YOLO
from wii.screen_warp import ScreenWarp
from wii_interfaces.msg import GameState
# import numpy as np
# import time
# import csv
# import math


class YoloNode(Node):
    """
    Use Yolo to identify scene objects.

    The raw camera image is warped to a front-on view of the TV screen before
    detection. The screen is found once at startup, and the same perspective
    matrix is reused for every frame after that.

    Subscribes
    ----------
    image_raw (sensor_msgs/msg/Image) - The raw camera image.

    Publishes
    ---------
    new_image (sensor_msgs/msg/Image) - The image with the detections.
    image (sensor_msgs/msg/Image) - The warped screen image (only if subscribed).
    image/compressed (sensor_msgs/msg/CompressedImage) - The warped screen image, compressed
        (only if subscribed).
    debug (sensor_msgs/msg/Image) - The camera image with the detected screen outlined
        (only if subscribed).

    Parameters
    ----------
    warp_screen (bool) - Whether to warp the camera image to the TV screen. Set false
                         when the input is already a front-on screen image.
    screen_min_area (int) - Minimum contour area in pixels to accept as the TV screen.
    model (string) - The Yolo model to use:
                     see docs.ultralytics.org for available values.
                     Default is yolo11n.pt.

    """

    def __init__(self):
        super().__init__('yolo_node')
        self.bridge = CvBridge()
        self.declare_parameter('model', value='yolo11n.pt')

        # input_path = '/home/tylermoran/Documents/Fall2026/ME_450_ES/tennis_data/singles_1.webm'
        # self.cap = cv2.VideoCapture(input_path)
        # if not self.cap.isOpened():
        #     raise RuntimeError(f'Error: Could not open video file {input_path}')

        # frequency = 1 / T
        # self.timer = self.create_timer(1 /30.0, self.video_callback)
        self.two_player = self.declare_parameter('two_player', False)

        self.model = YOLO(self.get_parameter('model').get_parameter_value().string_value)
        # BEGIN_CITATION [3]
        self.warp_screen = self.declare_parameter('warp_screen', True).value
        self.screen = ScreenWarp(self.declare_parameter('screen_min_area', 800000).value)
        # Keep only the newest frame so detection never works on a stale queued frame
        self.create_subscription(
            Image, 'image_raw', self.yolo_callback,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        )
        self.warped_pub = self.create_publisher(Image, 'image', 10)
        self.warped_compressed_pub = self.create_publisher(CompressedImage, 'image/compressed', 10)
        self.debug_pub = self.create_publisher(Image, 'debug', 10)
        # END_CITATION
        self.image_pub = self.create_publisher(Image, 'new_image', 10)
        self.game_state_pub = self.create_publisher(GameState, '/game_state', 10)

        template_replay_path = (
            Path(get_package_share_directory('wii'))
            / 'resources'
            / 'replay_template.png'
        )
        self.template_replay = cv2.imread(str(template_replay_path), 0)
        if self.template_replay is None:
            raise RuntimeError('Could not load replay template')

        template_win_path = (
            Path(get_package_share_directory('wii'))
            / 'resources'
            / 'win_template.png'
        )
        self.template_win = cv2.imread(str(template_win_path), 0)
        if self.template_win is None:
            raise RuntimeError('Could not load win template')

        # SAVE DATA TO CSV
        headers = ['PlayerX', 'PlayerY', 'BallX', 'BallY', 'Replay_Bool']
        with open('coordinates.csv', mode='w', newline='', encoding='utf-8') as file:
            row_to_write = ', '.join([str(x) for x in headers])
            file.write(row_to_write + '\n')

        file.close()
        # SAVE DATA TO CSV

    def video_callback(self):
        """Read a frame from the video."""
        success, frame = self.cap.read()
        if not success:
            self.timer.cancel()
            self.cap.release()
            self.get_logger().info('Video finished.')
            return
        # convert to ROS image message
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        # Call yolo model function with this frame
        self.yolo_callback(img_msg)

    # BEGIN_CITATION [3]
    def warp_to_screen(self, cv_image):
        """
        Warp the camera image to the TV screen.

        Until the screen is found, this tries to find it in each frame and
        returns None. After that, it only applies the saved perspective matrix.

        :returns: The warped image, or None if the screen has not been found yet.
        """
        if not self.screen.calibrated:
            tv_screen = self.screen.find_screen(cv_image)
            if self.screen.calibrate(tv_screen, cv_image.shape):
                self.get_logger().info('Screen Detected!')
            else:
                self.get_logger().info('Looking for the TV screen...', throttle_duration_sec=2.0)
            if self.debug_pub.get_subscription_count() > 0:
                if tv_screen is not None:
                    cv2.drawContours(cv_image, [tv_screen], -1, (0, 255, 0), 3)
                self.debug_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8'))
            return None

        warped = self.screen.warp(cv_image)
        if self.warped_pub.get_subscription_count() > 0:
            self.warped_pub.publish(self.bridge.cv2_to_imgmsg(warped, encoding='bgr8'))
        if self.warped_compressed_pub.get_subscription_count() > 0:
            self.warped_compressed_pub.publish(self.bridge.cv2_to_compressed_imgmsg(warped))
        if self.debug_pub.get_subscription_count() > 0:
            cv2.drawContours(cv_image, [self.screen.screen], -1, (0, 255, 0), 3)
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8'))
        return warped
    # END_CITATION

    def yolo_callback(self, image):
        """Identify all the objects in the scene."""
        # Convert to OpenCV
        cv_image = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        # BEGIN_CITATION [3]
        if self.warp_screen:
            cv_image = self.warp_to_screen(cv_image)
            if cv_image is None:
                return
        # END_CITATION
        height, width = cv_image.shape[:2]
        # crop_row_start = int(height * 0.6)
        # bottom_image = cv_image[crop_row_start:, :].copy()

        # TEMPLATE DETECTION #
        threshold = 0.7
        max_val_replay = 0.0
        max_val_replay_two_player = 0.0
        # max_val_win = 0.0

        if self.get_parameter('two_player').value is False:
            replay_crop_start = int(height * 0.8)
            replay_crop_end = int(width * 0.35)

            replay_image = cv_image[
                replay_crop_start:, :replay_crop_end
            ]

            # win_crop_start_h = 0
            # win_crop_start_h = int(height * 0)
            # win_crop_end_h = int(height * 0.2)
            # win_crop_start_w = int(width * 0.45)
            # win_crop_end_w = int(width* 0.55)

            # win_image = cv_image[
            #     win_crop_start_h:win_crop_end_h,  :
            # ]

            img_gray_replay = cv2.cvtColor(replay_image, cv2.COLOR_BGR2GRAY)
            # img_gray_win = cv2.cvtColor(win_image, cv2.COLOR_BGR2GRAY)

            res_replay = cv2.matchTemplate(
                img_gray_replay,
                self.template_replay,
                cv2.TM_CCOEFF_NORMED
            )
            # res_win = cv2.matchTemplate(
            #             img_gray_win,
            #             self.template_win,
            #             cv2.TM_CCOEFF_NORMED
            # )

            _, max_val_replay, _, max_loc_replay = cv2.minMaxLoc(res_replay)
            # _, max_val_win, _, max_loc_win = cv2.minMaxLoc(res_win)

            # self.get_logger().info(f'Replay score: {max_val_replay:.3f}')
            # self.get_logger().info(f'Win score: {max_val_win:.3f}')

        else:
            replay_crop_start = int(height * 0.8)
            replay_crop_end = int(width * 0.35)
            two_player_replay_img = cv_image[
                replay_crop_start:, :replay_crop_end
            ]
            img_gray_replay_two_player = cv2.cvtColor(two_player_replay_img, cv2.COLOR_BGR2GRAY)
            res_replay_two_player = cv2.matchTemplate(
                img_gray_replay_two_player,
                self.template_replay,
                cv2.TM_CCOEFF_NORMED
            )

            (
                _,
                max_val_replay_two_player,
                _,
                max_loc_replay_two_player,
            ) = cv2.minMaxLoc(res_replay_two_player)

        # END TEMPLATE DETECTION #

        # END TEMPLATE DETECTION #

        # Create empty messageint
        game_state_msg = GameState()

        if self.get_parameter('two_player').value is False:
            if max_val_replay >= threshold:
                game_state_msg.replay_detected = True
                replay_bool = 'True'
            else:
                game_state_msg.replay_detected = False
                replay_bool = 'False'
        else:

            if max_val_replay_two_player >= threshold:
                game_state_msg.replay_detected = True
                replay_bool = 'True'
            else:
                game_state_msg.replay_detected = False
                replay_bool = 'False'

        # if max_val_win >= threshold:
        #     game_state_msg.game_over = True
        #     win_bool = True
        #     self.get_logger().info('YOU WIN! Game over!')
        # else:
        #     game_state_msg.game_over = False
        #     win_bool = False

        # Only look at bottom 30%  of image ( use this for racket and player, not ball)
        crop_region_start = int(height * 0.7)
        # for two player img
        replay_crop_start_two_player = int(width * 0.50)
        two_player_img = cv_image[:, replay_crop_start_two_player:]

        # Run the model

        if self.get_parameter('two_player').value is False:
            results = self.model(cv_image, device=0, verbose=False, classes=[0, 32, 38])
        else:
            results = self.model(two_player_img, device=0, verbose=False, classes=[0, 32, 38])

        player_box = None
        ball_box = None
        closest_player_y2 = -1

        player_coords = (None, None)
        ball_coords = (None, None)

        for box in results[0].boxes:
            self.object = int(box.cls[0])
            # print(self.object)
            self.coord = box.xyxy
            # BEGIN_CITATION [5t]
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            # END_CITATION
            # print(f' object class {self.object[0]}')

            # Person
            if self.object == 0:
                if y2 > crop_region_start and y2 > closest_player_y2:
                    closest_player_y2 = y2
                    cx_player = (x1 + x2) / 2
                    cy_player = (y1 + y2) / 2
                    # print(f'coords person: {cx_player},{cy_player}')
                    game_state_msg.back_player_x = cx_player
                    game_state_msg.back_player_y = cy_player
                    player_box = (int(x1), int(y1), int(x2), int(y2))
                    player_coords = (cx_player, cy_player)

            # Sports Ball
            elif self.object == 32:
                cx_ball = (x1 + x2) / 2
                cy_ball = (y1 + y2) / 2
                # print(f'coords ball: {cx_ball},{cy_ball}')
                game_state_msg.ball_x = cx_ball
                game_state_msg.ball_y = cy_ball
                game_state_msg.ball_detected = True
                ball_box = (int(x1), int(y1), int(x2), int(y2))
                ball_coords = (cx_ball, cy_ball)

        # DRAW REPLAY TEMPLATE MATCH
        # frame = cv_image.copy()
        if max_val_replay >= threshold:
            w_r, h_r = self.template_replay.shape[::-1]
            # these are top left coordintes of best match
            x_r, y_r = max_loc_replay
            # Convert cropped coordinates to full image coordinates
            y_r = y_r + replay_crop_start
            cv2.rectangle(
                cv_image,
                (x_r, y_r),
                (x_r + w_r, y_r + h_r),
                (0, 255, 255),
                3
            )
        # if max_val_win >= threshold:
        #     h_w, w_w = self.template_win.shape[:2]

        #     x_w, y_w = max_loc_win

        #     # Convert cropped coordinates to full image coordinates
        #     y_w = y_w + win_crop_start_h

        #     cv2.rectangle(
        #         cv_image,
        #         (x_w, y_w),
        #         (x_w + w_w, y_w + h_w),
        #         (255, 0, 255),
        #         3
        #     )

        if max_val_replay_two_player >= threshold:
            h_w, w_w = self.template_win.shape[:2]

            x_w, y_w = max_loc_replay_two_player

            # Convert cropped coordinates to full image coordinates
            y_w = y_w + 0

            cv2.rectangle(
                cv_image,
                (x_w, y_w),
                (x_w + w_w, y_w + h_w),
                (255, 0, 255),
                3
            )

        # SAVE DATA to CSV
        row = [*player_coords, *ball_coords, replay_bool]  # TODO: change True back
        with open('coordinates.csv', mode='a', newline='', encoding='utf-8') as file:
            row_to_write = ', '.join([str(x) for x in row])
            file.write(row_to_write + '\n')
        file.close()
        # SAVE DATA to CSV

        # Draw
        if player_box is not None:
            x1, y1, x2, y2 = player_box
            cv2.rectangle(cv_image, (x1, y1), (x2, y2), (0, 255, 0), 3)

        if ball_box is not None:
            cv2.rectangle(cv_image, ball_box[:2], ball_box[2:], (0, 255, 255), 3)

        # convert to Ros msg
        new_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')

        # publish
        self.game_state_pub.publish(game_state_msg)
        self.image_pub.publish(new_msg)


def main():
    rclpy.init()
    node = YoloNode()
    rclpy.spin(node)
    rclpy.shutdown()
