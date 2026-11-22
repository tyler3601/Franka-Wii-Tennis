import rclpy
from ultralytics import YOLO
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2      


class YoloNode(Node):
    """
    Use Yolo to identify scene objects

    Subscribes
    ----------
    image (sensor_msgs/msg/Image) - The input image

    Publishes
    ---------
    new_image (sensor_msgs/msg/Image) - The image with the detections

    Parameters
    model (string) - The Yolo model to use: see docs.ultralytics.org for available values. Default is yolo11n.pt
    """
    def __init__(self):
        super().__init__("yolo_node")
        self.bridge = CvBridge()
        self.declare_parameter("model",value="yolo11n.pt")

        input_path = "/home/tylermoran/Documents/Fall2026/ME_450_ES/tennis_data/singles_1.webm"
        self.cap = cv2.VideoCapture(input_path)
        if not self.cap.isOpened():
            raise RuntimeError(f"Error: Could not open video file {input_path}")

        #frequency = 1 / T 
        self.timer = self.create_timer(1 /30.0, self.video_callback)


        self.model = YOLO(self.get_parameter("model").get_parameter_value().string_value)
        #self.create_subscription(Image, 'image', self.yolo_callback, 10)
        self.pub = self.create_publisher(Image, 'new_image', 10)

    def video_callback(self):
        """"Read a frame fromt the video"""
        success, frame = self.cap.read()
        if not success:
            self.timer.cancel()
            self.cap.release()
            self.get_logger().info("Video finished.")
            return
        #convert to ROS image message
        img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        # Call yolo model function with this frame 
        self.yolo_callback(img_msg)

    def yolo_callback(self, image):
        """Identify all the objects in the scene"""
        # Convert to OpenCV
        cv_image = self.bridge.imgmsg_to_cv2(image, desired_encoding='bgr8')
        # Run the model
        results = self.model(cv_image)

        # Loop through bouding boxes
        # we only pass in one frame so we use results[0]
        print("new frame")
        for box in results[0].boxes:
            self.object = box.cls
            #print(self.object)
            self.coord = box.xyxy

            cx = (self.coord[0][0] + self.coord[0][2]) / 2
            cy = (self.coord[0][1] + self.coord[0][3]) / 2

            print(f"coords: {cx},{cy}")
            #print(f"coords: {self.coord}")


        frame = results[0].plot()
        new_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        # publish
        self.pub.publish(new_msg)

def main():
    rclpy.init()
    node = YoloNode()
    rclpy.spin(node)
    rclpy.shutdown()