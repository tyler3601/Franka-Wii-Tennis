import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from ultralytics import YOLO

class ScreenProjector(Node):
    def __init__(self):
        super().__init__("screen_projector")
        self.bridge = CvBridge()
        self.create_subscription(Image, '/image_raw', self.receive_image, 10)
        self.pub = self.create_publisher(Image, '/projected_image', 10)
        self.model = YOLO("yolo11n.pt")

    def receive_image(self, image):
        cv_image = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        results = self.model(cv_image)
        frame = results[0].plot()
        new_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.pub.publish(new_msg)

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = ScreenProjector()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)