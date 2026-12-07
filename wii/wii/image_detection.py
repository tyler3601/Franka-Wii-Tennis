import rclpy
from ultralytics import YOLO
from wii_interfaces.msg import GameState
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2      
import numpy as np
from ament_index_python.packages import get_package_share_directory
from pathlib import Path
import time 
import csv
import math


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

        # input_path = "/home/tylermoran/Documents/Fall2026/ME_450_ES/tennis_data/singles_1.webm"
        # self.cap = cv2.VideoCapture(input_path)
        # if not self.cap.isOpened():
        #     raise RuntimeError(f"Error: Could not open video file {input_path}")

        #frequency = 1 / T 
        # self.timer = self.create_timer(1 /30.0, self.video_callback)


        self.model = YOLO(self.get_parameter("model").get_parameter_value().string_value)
        self.create_subscription(Image, 'image', self.yolo_callback, 1)
        self.image_pub = self.create_publisher(Image, 'new_image', 10)
        self.game_state_pub = self.create_publisher(GameState,'/game_state',10)

        template_replay_path = Path(get_package_share_directory("wii")) / "resources" / "replay_template.png"
        self.template_replay = cv2.imread(str(template_replay_path), 0)
        if self.template_replay is None:
            raise RuntimeError("Could not load replay template")

        # template_server_path = Path(get_package_share_directory("wii")) / "resources" / "server_template.png"
        # #self.template_server = cv2.imread(str(template_server_path), 0)
        # self.template_server = cv2.imread(str(template_server_path))
        # if self.template_server is None:
        #     raise RuntimeError("Could not load server template")

        # SAVE DATA TO CSV
        headers = ["PlayerX", "PlayerY", "BallX", "BallY", "Replay_Bool", "Server_Bool"]
        with open("coordinates.csv", mode="w", newline="", encoding="utf-8") as file:
            row_to_write = ", ".join([str(x) for x in headers])
            file.write(row_to_write + '\n')

        file.close()
        # SAVE DATA TO CSV

    def video_callback(self):
        """"Read a frame from the video"""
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
        # Read height and width of the image (3rd element is number of channels)
        height, width = cv_image.shape[:2]
        # Mask bottom 40% of image so we can look for baseline
        crop_row_start = int(height * 0.6) 
        bottom_image = cv_image[crop_row_start:, :].copy()
        # create white mask (for baseline)
        #white_mask = cv2.inRange(bottom_image, (200,200,200), (255,255,255))
        # detect white lines
        # = time.perf_counter()
        #lines = cv2.HoughLinesP(white_mask,rho=1,theta=np.pi/180,threshold = 40,minLineLength=150, maxLineGap =30)
        #end = time.perf_counter()
        #self.get_logger().info(f" Create lines time: {(end - start) * 1000:.2f} ms")


        ###### TEMPLATE DETECTION ########
        replay_crop_start = int(height * 0.8)
        replay_crop_end = int(width * 0.35)

        replay_image = cv_image[
            replay_crop_start:, :replay_crop_end
        ]

        # server_crop_start = int(height * .5)
        # server_crop_end = int(width * .25)
        # x_start = int(width * 0.2)
        # x_end   = int(width * 0.9)

        # server_image = cv_image[
        #     server_crop_start:, x_start:x_end
        # ]


        img_gray_replay = cv2.cvtColor(replay_image, cv2.COLOR_BGR2GRAY)
        #img_gray_server = cv2.cvtColor(server_image, cv2.COLOR_BGR2GRAY)

        res_replay = cv2.matchTemplate(
            img_gray_replay,
            self.template_replay,
            cv2.TM_CCOEFF_NORMED
        )
        # res_server = cv2.matchTemplate(
        #             server_image,
        #             self.template_server,
        #             cv2.TM_CCOEFF_NORMED
        # )

        threshold = 0.7
        _, max_val_replay, _, max_loc_replay = cv2.minMaxLoc(res_replay)
        #_, max_val_server, _, max_loc_server = cv2.minMaxLoc(res_server)

        # self.get_logger().info(f"Replay score: {max_val_replay:.3f}")
        if max_val_replay>= threshold:
            print(f"Replay detected! Location: {max_loc_replay}")
        
        # self.get_logger().info(f"Server score: {max_val_server:.3f}")
        # if max_val_server>= threshold:
        #     print(f"Server detected! Location: {max_loc_server}")
        ####### REPLAY DETECTION ########


        # Only look at bottom 30%  of image ( use this for racket and player, not ball)
        crop_region_start = int(height * 0.7)

        # Run the model
        #results = self.model(cv_image, verbose=False)
        results = self.model(cv_image, device=0, verbose=False, classes = [0,32,38])
        #self.get_logger().info(f"YOLO speed: {results[0].speed}")
        #self.get_logger().info(f"YOLO device: {self.model.device}")
        #self.get_logger().info(f"Inference device: {self.model.predictor.device}"


        # Create empty messageint
        game_state_msg = GameState()

        if max_val_replay >= threshold:
            game_state_msg.replay_detected = True
            replay_bool = "True"
        else:
            game_state_msg.replay_detected = False
            replay_bool = "False"

        game_state_msg.server_detected = False

        # if max_val_server >= threshold:
        #     game_state_msg.server_detected = True
        #     server_bool = "True"
        # else:
        #     game_state_msg.server_detected = False
        #     server_bool = "False"

        player_box = None
        racket_box = None
        ball_box = None
        closest_racket_y2 = -1
        closest_player_y2 = -1

        # Loop through bouding boxes
        # we only pass in one frame so we use results[0]
        # print("new frame")

        player_coords = (None,None)
        racket_coords = (None,None)
        ball_coords = (None,None)

        for box in results[0].boxes:
            self.object = int(box.cls[0])
            # print(self.object)
            self.coord = box.xyxy
            # BEGIN_CITATION [5t]
            x1, y1, x2, y2 = box.xyxy[0].tolist()
            # END_CITATION
            #print(f" object class {self.object[0]}")

            # Person 
            if self.object == 0:
                if y2 > crop_region_start and y2 > closest_player_y2:
                    closest_player_y2 = y2
                    cx_player = (x1 + x2) / 2
                    cy_player = (y1 + y2) / 2
                    #print(f"coords person: {cx_player},{cy_player}")
                    game_state_msg.back_player_x = cx_player 
                    game_state_msg.back_player_y = cy_player
                    player_box = (int(x1), int(y1), int(x2), int(y2))
                    player_coords = (cx_player,cy_player)

            # Sports Ball
            elif self.object == 32:
                cx_ball = (x1 + x2) / 2
                cy_ball = (y1 + y2) / 2
                # print(f"coords ball: {cx_ball},{cy_ball}")
                game_state_msg.ball_x = cx_ball
                game_state_msg.ball_y = cy_ball
                game_state_msg.ball_detected = True
                ball_box = (int(x1), int(y1), int(x2), int(y2))
                ball_coords = (cx_ball, cy_ball)

            # # Tennis Racket
            # elif self.object == 38:
            #     if y2 > crop_region_start and y2 > closest_racket_y2:
            #         closest_racket_y2 = y2
            #         cx_racket = (x1 + x2) / 2
            #         cy_racket = (y1 + y2) / 2
            #         # print(f"coords racket: {cx_racket},{cy_racket}")
            #         game_state_msg.back_racket_x = cx_racket
            #         game_state_msg.back_racket_y = cy_racket
            #         racket_box = (int(x1), int(y1), int(x2), int(y2))
            #         racket_coords = (cx_racket, cy_racket)
        
        # DRAW REPLAY TEMPLATE MATCH
        #frame = cv_image.copy()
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
        #frame = cv_image.copy()
        # if max_val_server >= threshold:
        #     self.get_logger().info("Made it here!")
        #     h_s, w_s = self.template_server.shape[:2]
        #     # these are top left coordintes of best match 
        #     x_s, y_s = max_loc_server
        #     x_s = x_s + x_start
        #     y_s = y_s + server_crop_start
        #     cv2.rectangle(
        #         cv_image,
        #         (x_s, y_s),
        #         (x_s + w_s, y_s + h_s),
        #         (0, 165, 255),
        #         3
        #     )
        horizontal_lines = []

        '''
        if lines is not None:

            #draw lines
            for line in lines:
                x1, y1, x2, y2 = line[0]

                #add angle filter to detected lines
                angle = np.degrees(np.arctan2(y2-y1,x2-x1))
                
                if abs(angle) < 10 or abs(angle) > 170:
                    horizontal_lines.append((x1, y1, x2,y2))
                    #cv2.line(frame, (x1, y1 + crop_row_start), (x2, y2 + crop_row_start), (0, 0, 255), 3)

            # Now we need co clean up the lines if a frame detected mutliple
            # will use simple approach by merging them by selecting most left point and right point
            points =[]

            #horizontal lines is a list of lists with 4 points per list
            for x1,y1,x2,y2 in horizontal_lines:
                points.append((x1,y1))
                points.append((x2,y2))

    
            if points:
                left_most_point = points[0]
                right_most_point = points[0]
                for point in points:
                    if point[0] < left_most_point[0]:
                        left_most_point = point

                
                for point in points:
                    if point[0] > right_most_point[0]:
                        right_most_point = point

                # print(f"Combined baseline: {left_most_point} -> {right_most_point}")
                cx_baseline_x1 = left_most_point[0]
                cx_baseline_y1 = left_most_point[1]
                cx_baseline_x2 = right_most_point[0]
                cx_baseline_y2 = right_most_point[1]

                game_state_msg.baseline_x1 = float(cx_baseline_x1)
                game_state_msg.baseline_y1 = float(cx_baseline_y1 + crop_row_start)
                game_state_msg.baseline_x2 = float(cx_baseline_x2)
                game_state_msg.baseline_y2 = float(cx_baseline_y2 + crop_row_start)
                cv2.line(
                    frame,
                    (int(cx_baseline_x1), int(cx_baseline_y1 + crop_row_start)),
                    (int(cx_baseline_x2), int(cx_baseline_y2 + crop_row_start)),
                    (0, 0, 255),
                    3
                )
        '''
        #SAVE DATA to CSV
        row = [*player_coords, *ball_coords, replay_bool, True] # TODO: change True back
        with open("coordinates.csv", mode="a", newline="", encoding="utf-8") as file:
            row_to_write = ", ".join([str(x) for x in row])
            file.write(row_to_write + '\n')
        file.close()
        #SAVE DATA to CSV

        #Draw
        if player_box is not None:
            x1, y1, x2, y2 = player_box
            cv2.rectangle(cv_image, (x1, y1), (x2, y2), (0, 255, 0), 3)

        # if racket_box is not None:
        #     cv2.rectangle(cv_image, racket_box[:2], racket_box[2:], (255, 0, 0), 3)

        if ball_box is not None:
            cv2.rectangle(cv_image, ball_box[:2], ball_box[2:], (0, 255, 255), 3)

        #convert to Ros msg
        new_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')

        # publish
        self.game_state_pub.publish(game_state_msg) 
        self.image_pub.publish(new_msg)

def main():
    rclpy.init()
    node = YoloNode()
    rclpy.spin(node)
    rclpy.shutdown()