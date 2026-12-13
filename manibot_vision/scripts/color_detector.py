#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
import cv2
from cv_bridge import CvBridge
import numpy as np


class ColorDetector(Node):
    def __init__(self):
        super().__init__('color_detector')

        self.bridge = CvBridge()

        self.subscription = self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            10
        )

        self.color_pub = self.create_publisher(
            String,
            '/detected_color',
            10
        )

        # >>> NEW <<<
        self.object_pub = self.create_publisher(
            String,
            '/detected_object',
            10
        )

        self.image_pub = self.create_publisher(
            Image,
            '/color_detector/image',
            10
        )

        self.get_logger().info("Color Detector Started (Tuned Colors & Range)")

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # TUNED COLOR RANGES
        # Green: Narrowed Hue to 40-80, increased Saturation to 100 to avoid blue-green
        # Blue: Hue 100-130, increased Saturation to 150 to ensure it's distinct from green
        color_ranges = {
            "red": [
                ((0, 160, 80), (8, 255, 255)),
                ((172, 160, 80), (180, 255, 255))
            ],
            "green": [((40, 100, 50), (75, 255, 255))],
            "blue": [((100, 90, 60), (124, 255, 255))]
        }

        detected_color = "none"
        obj_x, obj_y = -1, -1   # >>> NEW <<<

        for color, ranges in color_ranges.items():
            mask = None
            for lower, upper in ranges:
                temp_mask = cv2.inRange(hsv, lower, upper)
                mask = temp_mask if mask is None else mask + temp_mask

            contours, _ = cv2.findContours(
                mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE
            )

            for cnt in contours:
                area = cv2.contourArea(cnt)
                # TUNED AREA: Lowered from 3000 to 500 to detect objects further away
                if area > 200:
                    x, y, w, h = cv2.boundingRect(cnt)

                    # >>> NEW <<<
                    obj_x = x + w // 2
                    obj_y = y + h // 2

                    cv2.rectangle(
                        frame, (x, y), (x + w, y + h), (0, 255, 0), 2
                    )

                    cv2.putText(
                        frame,
                        color.upper(),
                        (x, y - 10),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.8,
                        (0, 255, 0),
                        2
                    )

                    detected_color = color
                    break

            if detected_color != "none":
                break

        # Publish detected color (UNCHANGED)
        self.color_pub.publish(String(data=detected_color))

        # >>> NEW <<<
        # Format: color,x,y
        self.object_pub.publish(
            String(data=f"{detected_color},{obj_x},{obj_y}")
        )

        self.image_pub.publish(
            self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        )


def main():
    rclpy.init()
    rclpy.spin(ColorDetector())
    rclpy.shutdown()


if __name__ == '__main__':
    main()



