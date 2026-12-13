#!/usr/bin/env python3
"""
Fingertip Detector Node

Detects a hand in the RGB camera stream using MediaPipe Hands and publishes
the index fingertip's pixel coordinates on /detected_object using the SAME
"<label>,x,y" string format the ColorTracker node already expects. This lets
you reuse the existing ColorTracker control loop unchanged -- just command it
to track the label "finger" instead of a color name (e.g. "red").

Install deps (on the machine running this node, inside your ROS venv):
    pip install mediapipe opencv-python

Topics:
    Subscribes: /camera/color/image_raw   (sensor_msgs/Image)
    Publishes:  /detected_object          (std_msgs/String)  "finger,x,y"
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import mediapipe as mp


class FingertipDetector(Node):

    # MediaPipe hand landmark index for the index fingertip
    INDEX_FINGERTIP = 8

    def __init__(self):
        super().__init__('fingertip_detector')

        self.bridge = CvBridge()

        # --- Parameters ---
        self.declare_parameter('label', 'finger')
        self.declare_parameter('max_num_hands', 1)
        self.declare_parameter('min_detection_confidence', 0.6)
        self.declare_parameter('min_tracking_confidence', 0.6)
        self.declare_parameter('publish_debug_image', False)

        self.label = self.get_parameter('label').value

        self.mp_hands = mp.solutions.hands
        self.hands = self.mp_hands.Hands(
            static_image_mode=False,
            max_num_hands=self.get_parameter('max_num_hands').value,
            min_detection_confidence=self.get_parameter('min_detection_confidence').value,
            min_tracking_confidence=self.get_parameter('min_tracking_confidence').value,
        )
        self.mp_draw = mp.solutions.drawing_utils

        # --- ROS Communications ---
        self.create_subscription(Image, '/camera/color/image_raw', self.image_cb, 10)
        self.detected_pub = self.create_publisher(String, '/detected_object', 10)

        self.publish_debug_image = self.get_parameter('publish_debug_image').value
        if self.publish_debug_image:
            self.debug_pub = self.create_publisher(Image, '/fingertip_debug_image', 10)

        self.get_logger().info(f"Fingertip Detector Node Started (label='{self.label}')")

    def image_cb(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f"Image conversion error: {e}")
            return

        h, w, _ = frame.shape
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        rgb.flags.writeable = False
        result = self.hands.process(rgb)

        if result.multi_hand_landmarks:
            # Use the first detected hand
            hand_landmarks = result.multi_hand_landmarks[0]
            tip = hand_landmarks.landmark[self.INDEX_FINGERTIP]

            # Convert normalized [0,1] coords to pixel coords
            x_px = int(tip.x * w)
            y_px = int(tip.y * h)

            # Clamp to image bounds just in case
            x_px = max(0, min(w - 1, x_px))
            y_px = max(0, min(h - 1, y_px))

            msg_out = String()
            msg_out.data = f"{self.label},{x_px},{y_px}"
            self.detected_pub.publish(msg_out)

            if self.publish_debug_image:
                self.mp_draw.draw_landmarks(frame, hand_landmarks, self.mp_hands.HAND_CONNECTIONS)
                cv2.circle(frame, (x_px, y_px), 8, (0, 255, 0), -1)

        # If no hand found, we simply publish nothing this cycle.
        # The tracker's detection_timeout (1.0s default) will make the robot
        # stop automatically once detections go stale.

        if self.publish_debug_image:
            try:
                debug_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
                self.debug_pub.publish(debug_msg)
            except Exception as e:
                self.get_logger().error(f"Debug image publish error: {e}")

    def destroy_node(self):
        self.hands.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = FingertipDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()