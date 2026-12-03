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
        self.pub = self.create_publisher(Image, '/image', 10)
        self.bounding_pub = self.create_publisher(Image, '/bounding_boxes', 10)
        self.debug_pub = self.create_publisher(Image, '/debug', 10)
        self.model = YOLO("yolo11m.pt")

    def receive_image(self, image):
        cv_image = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        results = self.model.track(cv_image, verbose=False)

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
                output_pts = np.float32([[0, 0], [0, 1080], [1920, 1080], [1920, 0]])
                M = cv2.getPerspectiveTransform(input_pts, output_pts)
                out = cv2.warpPerspective(cv_image,M,(1920, 1080),flags=cv2.INTER_LINEAR)

                gray_image = cv2.cvtColor(out, cv2.COLOR_BGR2GRAY)
                corners = cv2.goodFeaturesToTrack(gray_image, 4, 0.05, 200, blockSize=7)
                corners = np.int32(corners)
        
                for i in corners:
                    x, y = i.ravel()
                    cv2.circle(cv_image, (x, y), 3, (0, 0, 255), -1) 
        
                new_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
                self.debug_pub.publish(new_msg)

                # END_CITATION
                new_msg = self.bridge.cv2_to_imgmsg(out, encoding='bgr8')
                self.pub.publish(new_msg)

        frame = results[0].plot()
        new_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.bounding_pub.publish(new_msg)

        # cleaned_corners = []

        # for i in corners:
        #     cleaned_corners.append(i[0])

        # # Get the input points in the correct order
        # input_pts = [[], [], [], []]

        # # Find the top left corner
        # smallest_x = 1920
        # smallest_y = 1080
        # index_to_remove = 0
        # i = 0
        # for point in cleaned_corners:
        #     if point[0] < smallest_x and point[1] < smallest_y:
        #         smallest_x = point[0]
        #         smallest_y = point[1]
        #         index_to_remove = i
        #     i += 1
        # input_pts[0] = [smallest_x, smallest_y]

        # # Find the top right corner
        # del cleaned_corners[index_to_remove]
        # smallest_y = 1080
        # index_to_remove = 0
        # i = 0
        # for point in cleaned_corners:
        #     if point[1] < smallest_y:
        #         smallest_y = point[1]
        #         index_to_remove = i
        #     i += 1
        # input_pts[1] = [cleaned_corners[index_to_remove][0], smallest_y]

        # # Find the bottom left corner
        # del cleaned_corners[index_to_remove]
        # smallest_x = 1920
        # index_to_remove = 0
        # i = 0
        # for point in cleaned_corners:
        #     if point[0] < smallest_x:
        #         smallest_x = point[0]
        #         index_to_remove = i
        #     i += 1
        # input_pts[2] = [smallest_x, cleaned_corners[index_to_remove][1]]

        # # Find the bottom right corner
        # input_pts[3] = [cleaned_corners[0][0], cleaned_corners[0][1]]
            

        # input_pts = np.float32(input_pts)
        # output_pts = np.float32([[0, 0], [1920, 0], [0, 1080], [1920, 1080]])
        # M = cv2.getPerspectiveTransform(input_pts, output_pts)
        # out = cv2.warpPerspective(cv_image,M,(1920, 1080),flags=cv2.INTER_LINEAR)

        # new_msg = self.bridge.cv2_to_imgmsg(out, encoding='bgr8')
        # self.pub.publish(new_msg)


        # for box in results[0].boxes:
        #     self.object = int(box.cls[0])
        #     if self.object == 62 or self.object == 63:
        #         # BEGIN_CITATION [5t]
        #         x1, y1, x2, y2 = box.xyxy[0].tolist()   
        #         # END_CITATION

        #         # Top left corner: (x1, y1), bottom right corner: (x2, y2)
        #         # Top right corner: (x2, y1), bottom left corner: (x1, y2)

        #         # BEGIN_CITATION: https://theailearner.com/tag/cv2-warpperspective/
        #         # input_pts = np.float32([[x1, y1], [x1, y2], [x2, y2], [x2, y1]])
        #         # output_pts = np.float32([[0, 0], [0, 1080], [1920, 1080], [1920, 0]])
        #         # M = cv2.getPerspectiveTransform(input_pts, output_pts)
        #         # out = cv2.warpPerspective(cv_image,M,(1920, 1080),flags=cv2.INTER_LINEAR)

        #         # # END_CITATION
        #         # new_msg = self.bridge.cv2_to_imgmsg(out, encoding='bgr8')
        #         # self.pub.publish(new_msg)
        
        # frame = results[0].plot()
        # new_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        # self.bounding_pub.publish(new_msg)

def main(args=None):
    try:
        with rclpy.init(args=args):
            node = ScreenProjector()
            rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main(sys.argv)