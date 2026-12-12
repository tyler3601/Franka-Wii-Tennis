import sys

import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from sensor_msgs.msg import Image
from ultralytics import YOLO


class ScreenProjector(Node):
    def __init__(self):
        super().__init__('screen_projector')
        self.bridge = CvBridge()
        self.two_player = self.declare_parameter('two_player', False)
        self.create_subscription(Image, '/image_raw', self.receive_image, 10)
        self.pub = self.create_publisher(Image, '/image', 10)
        self.compressed_pub = self.create_publisher(CompressedImage, '/image/compressed', 10)
        self.bounding_pub = self.create_publisher(
            CompressedImage, '/bounding_boxes/compressed', 10
        )
        self.debug_pub = self.create_publisher(Image, '/debug', 10)
        self.model = YOLO('yolo11m.pt')
        self.saved_contours = None
        self.model = YOLO('yolo11n.pt')

    def receive_image(self, image):
        """Receives image from camera, corrects perspective, publishes corrected image."""
        cv_image = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')

        if self.saved_contours is None:
            # BEGIN_CITATION [7]
            gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (11, 11), 0)
            edges = cv2.Canny(blurred, 50, 150)

            contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)

            # Sorting the contours so we can find the largest polygonal object
            contours = sorted(contours, key=cv2.contourArea, reverse=True)[:10]

            tv_screen = None
            # The largest set of contours is probably the tv screen
            for c in contours:
                peri = cv2.arcLength(c, True)
                approx = cv2.approxPolyDP(c, 0.02 * peri, True)

                if len(approx) == 4:
                    tv_screen = approx
                    break

            # END_CITATION
            if tv_screen is not None:
                cv2.drawContours(cv_image, [tv_screen], -1, (0, 255, 0), 3)
                # If the perimeter is greater than a certain level, it is likely the TV screen
                # Make sure that the TV screen is big enough for good CV
                if cv2.contourArea(tv_screen) > 700000:
                    self.get_logger().info('Screen Detected!')
                    # Save the screen contours
                    self.saved_contours = tv_screen
            msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
            self.debug_pub.publish(msg)

        else:
            input_pts = [[], [], [], []]
            # Draw indicators on the screen showing that calibration is compelte
            cv2.drawContours(cv_image, [self.saved_contours], -1, (0, 255, 0), 3)
            msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
            self.debug_pub.publish(msg)
            cleaned_corners = [i[0] for i in self.saved_contours]

            # Find the top left corner in cleaned_corners by seeing if its in the top left quadrant
            for point in cleaned_corners:
                if point[0] < 960 and point[1] < 640:
                    input_pts[0] = [point[0], point[1]]

            # Find the top right corner
            for point in cleaned_corners:
                if point[0] > 960 and point[1] < 640:
                    input_pts[1] = [point[0], point[1]]

            # Find the bottom left corner
            for point in cleaned_corners:
                if point[0] < 960 and point[1] > 640:
                    input_pts[2] = [point[0], point[1]]

            # Lastly, the bottom right corner
            for point in cleaned_corners:
                if point[0] > 960 and point[1] > 640:
                    input_pts[3] = [point[0], point[1]]

            # Perform a perspective transformation to get a clean 2D image
            size = (1920, 1080)
            output_pts = np.float32([[0, 0], [1920, 0], [0, 1080], [1920, 1080]])
            M = cv2.getPerspectiveTransform(np.float32(input_pts), output_pts)
            out = cv2.warpPerspective(cv_image, M, size, flags=cv2.INTER_LINEAR)
            new_msg = self.bridge.cv2_to_imgmsg(out, encoding='bgr8')
            self.pub.publish(new_msg)
            compressed_msg = self.bridge.cv2_to_compressed_imgmsg(out)
            self.compressed_pub.publish(compressed_msg)


def main(args=None):
    try:
        with rclpy.init(args=args):
            node = ScreenProjector()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)
