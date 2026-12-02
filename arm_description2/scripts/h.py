#!/usr/bin/env python3

import cv2
import mediapipe as mp
import rclpy
from cv_bridge import CvBridge, CvBridgeError
from rclpy.node import Node
from sensor_msgs.msg import Image

mp_hands = mp.solutions.hands
mp_drawing = mp.solutions.drawing_utils
mp_styles = mp.solutions.drawing_styles

MARGIN = 10  # pixels
FONT_SIZE = 1
FONT_THICKNESS = 1
HANDEDNESS_TEXT_COLOR = (88, 205, 54)

HAND_CONNECTIONS = [
    (0, 1), (1, 2), (2, 3), (3, 4), (0, 5), (5, 6), (6, 7), (7, 8),
    (5, 9), (9, 10), (10, 11), (11, 12), (9, 13), (13, 14), (14, 15),
    (15, 16), (13, 17), (17, 18), (18, 19), (19, 20), (0, 17)]

# (tip, pip) landmark indices for index, middle, ring, pinky
FINGERS = [(8, 6), (12, 10), (16, 14), (20, 18)]


class HandDetectNode(Node):
    def __init__(self):
        super().__init__("armcontrol_node")
        self.bridge = CvBridge()

        self.pub = self.create_publisher(Image, "handdetect_image", 10)
        self.sub = self.create_subscription(Image, "/image_raw", self.image_callback, 10)

        self.hands = mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=2,
            min_detection_confidence=0.8,
            min_tracking_confidence=0.5,
        )
        self.get_logger().info("Hand detection started!")

    def image_callback(self, msg):
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except CvBridgeError as e:
            self.get_logger().error(f"Error converting image: {e}")
            return

        rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        rgb.flags.writeable = False
        results = self.hands.process(rgb)
        rgb.flags.writeable = True

        annotated = bgr.copy()
        height, width, _ = annotated.shape

        if results.multi_hand_landmarks:
            for hand_landmarks, handedness in zip(
                results.multi_hand_landmarks, results.multi_handedness
            ):
                mp_drawing.draw_landmarks(
                    annotated,
                    hand_landmarks,
                    mp_hands.HAND_CONNECTIONS,
                    mp_styles.get_default_hand_landmarks_style(),
                    mp_styles.get_default_hand_connections_style(),
                )

                # Label with handedness above the hand's bounding box
                xs = [lm.x for lm in hand_landmarks.landmark]
                ys = [lm.y for lm in hand_landmarks.landmark]
                text_x = int(min(xs) * width)
                text_y = max(int(min(ys) * height) - MARGIN, 20)
                label = handedness.classification[0].label
                cv2.putText(
                    annotated, label, (text_x, text_y),
                    cv2.FONT_HERSHEY_DUPLEX, FONT_SIZE,
                    HANDEDNESS_TEXT_COLOR, FONT_THICKNESS, cv2.LINE_AA,
                )

        try:
            out = self.bridge.cv2_to_imgmsg(annotated, "bgr8")
            out.header = msg.header
        except CvBridgeError as e:
            self.get_logger().error(f"Error converting image to ROS message: {e}")
            return

        self.pub.publish(out)

    def destroy_node(self):
        self.hands.close()
        super().destroy_node()


    


def main(args=None):
    rclpy.init(args=args)
    node = HandDetectNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()