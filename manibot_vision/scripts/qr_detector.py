#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String # Import String message type
from cv_bridge import CvBridge
import cv2
from pyzbar import pyzbar

class QRDetector(Node):
    def __init__(self):
        super().__init__('qr_detector')

        self.bridge = CvBridge()

        # Publisher for the raw QR code text
        self.command_pub = self.create_publisher(
            String,
            '/robot/command_string', # New topic for the executor node
            10
        )

        # Subscription to the camera image topic
        self.create_subscription(
            Image,
            '/camera/color/image_raw',
            self.image_callback,
            10
        )

        # Publisher for the annotated image (optional, for visualization)
        self.image_pub = self.create_publisher(
            Image,
            '/qr_detector/image',
            10
        )

        self.get_logger().info("QR Detector (pyzbar) Started and publishing to /robot/command_string")

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')

        qr_codes = pyzbar.decode(frame)

        for qr in qr_codes:
            x, y, w, h = qr.rect
            data = qr.data.decode('utf-8')

            # --- New Logic: Publish the command ---
            command_msg = String()
            command_msg.data = data
            self.command_pub.publish(command_msg)
            # -------------------------------------

            # Draw bounding box
            cv2.rectangle(
                frame, (x, y), (x + w, y + h),
                (0, 255, 0), 2
            )

            # Draw text
            cv2.putText(
                frame, data,
                (x, y - 10),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                (0, 255, 0),
                2
            )

            self.get_logger().info(f"QR Code Detected and Sent: {data}")

        self.image_pub.publish(
            self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        )

def main():
    rclpy.init()
    qr_detector_node = QRDetector()
    rclpy.spin(qr_detector_node)
    qr_detector_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
