import sys
import cv2
import numpy as np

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
        self.bounding_pub = self.create_publisher(Image, '/bounding_boxes', 10)
        self.model = YOLO("yolo11n.pt")

    def receive_image(self, image):
        cv_image = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        results = self.model(cv_image, verbose=False)
        
        # Looking for the TV or laptop bounding box
        for box in results[0].boxes:
            self.object = int(box.cls[0])
            if self.object == 62 or self.object == 63:
                # BEGIN_CITATION [5t]
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                # END_CITATION

                # Top left corner: (x1, y1), bottom right corner: (x2, y2)
                # Top right corner: (x2, y1), bottom left corner: (x1, y2)

                # BEGIN_CITATION: https://theailearner.com/tag/cv2-warpperspective/
                input_pts = np.float32([[x1, y1], [x1, y2], [x2, y2], [x2, y1]])
                output_pts = np.float32([[0, 0], [0, 720], [1280, 720], [1280, 0]])
                self.get_logger().info(str(input_pts))
                M = cv2.getPerspectiveTransform(input_pts, output_pts)
                out = cv2.warpPerspective(cv_image,M,(1280, 720),flags=cv2.INTER_LINEAR)

                # END_CITATION
                new_msg = self.bridge.cv2_to_imgmsg(out, encoding='bgr8')
                self.pub.publish(new_msg)
        
        frame = results[0].plot()
        new_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.bounding_pub.publish(new_msg)

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = ScreenProjector()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)