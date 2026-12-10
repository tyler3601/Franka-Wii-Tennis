import sys

import cv2
from cv_bridge import CvBridge

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image

from wii.screen_warp import ScreenWarp


class ScreenProjector(Node):
    """
    Standalone screen warp for viewing the front-on screen without running YOLO.

    The image_detection node now does this warp itself, so this node is not
    part of the main launch. It is kept for checking the screen calibration.

    Subscribes
    ----------
    image_raw (sensor_msgs/msg/Image) - The raw camera image

    Publishes
    ---------
    image (sensor_msgs/msg/Image) - The warped screen image
    image/compressed (sensor_msgs/msg/CompressedImage) - The warped screen image, compressed
    debug (sensor_msgs/msg/Image) - The camera image with the detected screen outlined

    Parameters
    ----------
    screen_min_area (int) - Minimum contour area in pixels to accept as the TV screen

    """

    def __init__(self):
        super().__init__('screen_projector')
        self.bridge = CvBridge()
        self.two_player = self.declare_parameter('two_player', False)
        min_area = self.declare_parameter('screen_min_area', 800000).value
        # BEGIN_CITATION [3]
        self.screen = ScreenWarp(min_area)
        # END_CITATION
        self.create_subscription(Image, '/image_raw', self.receive_image, 1)
        self.pub = self.create_publisher(Image, '/image', 10)
        self.compressed_pub = self.create_publisher(CompressedImage, '/image/compressed', 10)
        self.debug_pub = self.create_publisher(Image, '/debug', 10)

    def receive_image(self, image):
        """Find the screen until it is found, then warp every frame."""
        cv_image = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')

        # BEGIN_CITATION [3]
        if not self.screen.calibrated:
            tv_screen = self.screen.find_screen(cv_image)
            if self.screen.calibrate(tv_screen, cv_image.shape):
                self.get_logger().info('Screen Detected!')
            if tv_screen is not None:
                cv2.drawContours(cv_image, [tv_screen], -1, (0, 255, 0), 3)
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8'))
            return

        out = self.screen.warp(cv_image)
        if self.pub.get_subscription_count() > 0:
            self.pub.publish(self.bridge.cv2_to_imgmsg(out, encoding='bgr8'))
        if self.compressed_pub.get_subscription_count() > 0:
            self.compressed_pub.publish(self.bridge.cv2_to_compressed_imgmsg(out))
        if self.debug_pub.get_subscription_count() > 0:
            cv2.drawContours(cv_image, [self.screen.screen], -1, (0, 255, 0), 3)
            self.debug_pub.publish(self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8'))
        # END_CITATION


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = ScreenProjector()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
