#!/usr/bin/env python3

import cv2
import mediapipe as mp
import numpy as np
import requests

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray


class HandGestureTeleop(Node):

    def __init__(self):

        super().__init__('hand_gesture_teleop')

        self.get_logger().info("Hand Gesture Teleop Started")

        #### End-Effector Target publisher
        self.ee_target_pub = self.create_publisher(Float64MultiArray, '/ee_target', 10)

        #### Video Stream URL
        self.cap = cv2.VideoCapture(0, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.get_logger().warn("No local camera found.")
            # stream_url = input(
            #     "Enter stream URL (e.g. http://<ip>:5001/video): "
            # )
            self.declare_parameter('stream_url', '')
            stream_url = self.get_parameter('stream_url').get_parameter_value().string_value
            self.cap = cv2.VideoCapture(stream_url)
            if not self.cap.isOpened():
                self.get_logger().error("Failed to open stream URL")
                exit()
            self.get_logger().info(f"Using stream: {stream_url}")
        else:
            self.get_logger().info("Using local camera")

        # Reduce latency (important for teleop)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)

        #### Media Pipe Hand detection Initialisation
        self.mp_hands = mp.solutions.hands

        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=2,
            min_detection_confidence=0.7,
            min_tracking_confidence=0.7
        )

        self.mp_draw = mp.solutions.drawing_utils

        cv2.namedWindow("Hand Gesture Teleop", cv2.WINDOW_NORMAL)

        #### Camera Window Resize
        cv2.resizeWindow("Hand Gesture Teleop", 960, 540)

        #### Left Arm Initial Values
        self.left_x = 0.2
        self.left_y = 0.2
        self.left_grip = 0.0
        self.left_theta = 0.0

        #### Right Arm Initial Values
        self.right_x = 0.2
        self.right_y = 0.2
        self.right_grip = 0.0
        self.right_theta = 0.0

        #### Frame Processing Frequency
        self.timer = self.create_timer(0.03, self.process_frame)

    #########################
    #### PROCESS FRAME ######
    #########################
    def process_frame(self):

        try:
            ret, frame = self.cap.read()
            if not ret:
                self.get_logger().warn("Frame capture failed")
                return

        except Exception as e:
            self.get_logger().warn(f"Stream error: {e}")
            return

        if frame is None:
            return

        #### Flip the orignal image
        frame = cv2.flip(frame, 1)
        h, w, _ = frame.shape

        #### RGB
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)

        results = self.hands.process(rgb)

        #### Hand Detection and Coordinate Calculation
        if results.multi_hand_landmarks and results.multi_handedness:

            for hand_landmarks, handedness in zip(results.multi_hand_landmarks, results.multi_handedness):

                label = handedness.classification[0].label

                #### Index Tip landmark detection
                index_tip = hand_landmarks.landmark[8]

                #### Thumb Tip landmark detection
                thumb_tip = hand_landmarks.landmark[4]

                #### Mid point calculation between index_tip and thumb
                mid_x = (index_tip.x + thumb_tip.x) / 2.0
                mid_y = (index_tip.y + thumb_tip.y) / 2.0

                
                #### Pinch Distance Calculation
                dist = np.sqrt((index_tip.x - thumb_tip.x) ** 2 + (index_tip.y - thumb_tip.y) ** 2)

                #### Grip status
                grip = 0.0 if dist < 0.05 else 255.0

                #### Normalize Left Hand Coordinates and angles
                if label == "Left":

                    # midpoint x already in 0→1
                    raw_x = (mid_x - 0.5) * 2.0

                    # clamp anything > 0
                    raw_x = min(raw_x, 0.0)

                    # map -1→0  TO  -0.5→0.5
                    norm_x = np.interp( raw_x, [-1.0, 0.0], [-0.5, 0.5])

                    # Y mapping
                    norm_y = 0.15 + (1.0 - mid_y) * (0.6 - 0.15)
                    norm_y = np.clip(norm_y, 0.15, 0.6)

                    self.left_x = norm_x
                    self.left_y = norm_y
                    self.left_grip = grip
                    theta = np.arctan2(-(index_tip.y - thumb_tip.y), index_tip.x - thumb_tip.x )
                    theta = round(np.clip((3.14 - theta if theta > 0 else (-3.14 - theta)),-1.57,1.57),2)
                    theta = np.interp(theta,[-1.57, 1.57],[-2.0, 2.0])
                    self.left_theta = theta

                #### Normalize Left Hand Coordinates and angles
                else:

                    raw_x = (mid_x - 0.5) * 2.0

                    # clamp anything < 0
                    raw_x = max(raw_x, 0.0)

                    # map 0→1 TO -0.5→0.5
                    norm_x = np.interp(
                        raw_x,
                        [0.0, 1.0],
                        [-0.5, 0.5]
                    )

                    # Y mapping
                    norm_y = 0.15 + (1.0 - mid_y) * (0.6 - 0.15)

                    norm_y = np.clip(norm_y, 0.15, 0.6)

                    self.right_x = norm_x
                    self.right_y = norm_y
                    self.right_grip = grip
                    theta = np.clip(round(np.arctan2(-(index_tip.y - thumb_tip.y), index_tip.x - thumb_tip.x ),2),-1.57,1.57)
                    theta = np.interp(theta,[-1.57, 1.57],[-2.0, 2.0])
                    self.right_theta = theta


                #### Visuals on the Camera window
                ix = int(index_tip.x * w)
                iy = int(index_tip.y * h)

                tx = int(thumb_tip.x * w)
                ty = int(thumb_tip.y * h)

                mx = int(mid_x * w)
                my = int(mid_y * h)

                cv2.putText(
                    frame,
                    f"X:{norm_x:.2f} Y:{norm_y:.2f}",
                    (mx - 50, my + 30),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0, 255, 0),
                    2
                )

                cv2.circle(frame, (ix, iy), 8, (0,255,0), -1)
                cv2.circle(frame, (tx, ty), 8, (255,0,0), -1)
                cv2.circle(frame, (mx, my), 10, (0,0,255), -1)

                cv2.line(frame, (ix, iy), (tx, ty), (255,255,0), 3)

                cv2.putText(
                    frame,
                    f"{label} Grip:{grip} Theta: {theta}",
                    (mx, my - 20),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.7,
                    (0,255,255),
                    2
                )

        #### Publish the End Effector Coordinates on /ee_target
        msg = Float64MultiArray()
        msg.data = [
            self.left_x,
            self.left_y,
            self.left_grip,
            self.left_theta,
            self.right_x,
            self.right_y,
            self.right_grip,
            self.right_theta
        ]
        self.ee_target_pub.publish(msg)

        #### Display
        cv2.imshow("Hand Gesture Teleop", frame)
        cv2.waitKey(1)


#########################
#### MAIN FUNCTION ######
#########################
def main(args=None):

    rclpy.init(args=args)
    node = HandGestureTeleop()
    rclpy.spin(node)
    node.destroy_node()
    cv2.destroyAllWindows()
    rclpy.shutdown()


if __name__ == '__main__':
    main()