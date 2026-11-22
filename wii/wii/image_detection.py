import rclpy
from ultralytics import YOLO
from wii_interfaces.msg import GameState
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
        self.image_pub = self.create_publisher(Image, 'new_image', 10)
        self.game_state_pub = self.create_publisher(GameState,'/game_state',10)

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

        # Create empty message
        game_state_msg = GameState()

        # Loop through bouding boxes
        # we only pass in one frame so we use results[0]
        print("new frame")
        for box in results[0].boxes:
            self.object = int(box.cls[0])
            print(self.object)
            self.coord = box.xyxy
            # BEGIN_CITATION [5t]
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            # END_CITATION
            #print(f" object class {self.object[0]}")

            # Person 
            if self.object == 0:
                cx_player = (x1 + x2) / 2
                cy_player = (y1 + y1) / 2
                print(f"coords person: {cx_player},{cy_player}")
                game_state_msg.player_x = cx_player 
                game_state_msg.player_y = cy_player

            # Sports Ball
            elif self.object == 32:
                cx_ball = (x1 + x2) / 2
                cy_ball = (y1 + y2) / 2
                print(f"coords ball: {cx_ball},{cy_ball}")
                game_state_msg.ball_x = cx_ball
                game_state_msg.ball_y = cy_ball

            # Tennis Racket
            elif self.object == 38:
                cx_racket = (x1 + x2) / 2
                cy_racket = (y1 + y2) / 2
                print(f"coords racket: {cx_racket},{cy_racket}")
                game_state_msg.racket_x = cx_racket
                game_state_msg.racket_y = cy_racket
            

        frame = results[0].plot()
        new_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')

        '''
        game_state_msg.baseline_x1 = cx_baseline_x1
        game_state_msg.baseline_x1 = cx_baseline_x1
        game_state_msg.baseline_x1 = cx_baseline_x1
        game_state_msg.baseline_x1 = cx_baseline_x1
        '''
        # publish
        self.game_state_pub.publish(game_state_msg) 
        self.image_pub.publish(new_msg)

def main():
    rclpy.init()
    node = YoloNode()
    rclpy.spin(node)
    rclpy.shutdown()