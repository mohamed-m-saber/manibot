#!/usr/bin/env python3
"""
Fingertip Tracker Node

Same control logic as the original ColorTracker, but tracks a target
published on /detected_object by fingertip_detector.py (label "finger")
instead of a color-blob detector.

Run alongside fingertip_detector.py:
    ros2 run <pkg> fingertip_detector
    ros2 run <pkg> fingertip_tracker

To start/stop tracking:
    ros2 topic pub /tracking_command std_msgs/String "data: 'finger'"
    ros2 topic pub /tracking_command std_msgs/String "data: 'stop'"

Or set the 'default_target' parameter to 'finger' to start tracking
immediately on launch without publishing a command.
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import numpy as np


class FingertipTracker(Node):
    """
    Stabilized ROS 2 Node for fingertip tracking.
    """

    def __init__(self):
        super().__init__('fingertip_tracker')

        self.bridge = CvBridge()

        # --- Parameters ---
        self.declare_parameter('default_target', 'stop')

        # State variables
        self.target_label = self.get_parameter('default_target').value.lower()
        self.obj_label = None
        self.obj_x = -1
        self.obj_y = -1
        self.depth_image = None
        self.last_obj_time = self.get_clock().now()

        # --- Parameters (Tuned for Stability) ---
        self.image_width = 640
        self.image_height = 480

        # Control Gains (Balanced to prevent twitching)
        self.Kp_angular = 0.003
        self.Kp_linear = 1.0

        # Thresholds
        self.target_distance = 0.5      # meters
        # Fingertips are a small, jittery target -- widen the deadzone and
        # tolerance a bit relative to the color-cube defaults to avoid
        # chasing natural hand tremor.
        self.deadzone_x = 20
        self.dist_tolerance = 0.05

        # Speed Limits
        self.max_linear_speed = 0.22
        self.max_angular_speed = 1.0

        # Timeout
        self.detection_timeout = 1.0

        # --- ROS Communications ---
        self.create_subscription(String, '/tracking_command', self.cmd_cb, 10)
        self.create_subscription(String, '/detected_object', self.obj_cb, 10)
        self.create_subscription(Image, '/camera/depth/image_raw', self.depth_cb, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Control Loop Timer (20Hz)
        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            f"Fingertip Tracker Node Started (target='{self.target_label}')"
        )

    def cmd_cb(self, msg):
        self.target_label = msg.data.lower()
        self.get_logger().info(f"New Target: {self.target_label}")

    def obj_cb(self, msg):
        try:
            data = msg.data.split(',')
            if len(data) >= 3:
                self.obj_label = data[0].lower()
                self.obj_x = int(data[1])
                self.obj_y = int(data[2])
                self.last_obj_time = self.get_clock().now()
        except Exception as e:
            self.get_logger().error(f"Failed to parse object data: {e}")

    def depth_cb(self, msg):
        try:
            self.depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f"Depth image conversion error: {e}")

    def get_depth_at_pixel(self, x, y):
        if self.depth_image is None:
            return None
        try:
            h, w = self.depth_image.shape
            depths = []
            for dy in [-1, 0, 1]:
                for dx in [-1, 0, 1]:
                    nx, ny = x + dx, y + dy
                    if 0 <= ny < h and 0 <= nx < w:
                        val = self.depth_image[ny, nx]
                        if not (np.isnan(val) or np.isinf(val) or val <= 0):
                            depths.append(val)

            if not depths:
                return None

            depth_val = np.median(depths)

            # **IMPORTANT:** Adjust based on your camera driver's units.
            if depth_val > 10.0:  # assumes values > 10 are millimeters
                return float(depth_val) / 1000.0
            return float(depth_val)  # already in meters

        except Exception:
            pass
        return None

    def control_loop(self):
        cmd = Twist()
        now = self.get_clock().now()

        if self.target_label == "stop":
            self.cmd_vel_pub.publish(cmd)
            return

        time_since_last_detect = (now - self.last_obj_time).nanoseconds / 1e9
        if time_since_last_detect > self.detection_timeout or self.obj_label != self.target_label:
            self.cmd_vel_pub.publish(cmd)
            return

        # 1. Rotation Control (Angular Z)
        center_x = self.image_width // 2
        error_x = center_x - self.obj_x  # positive error -> target is to the left

        if abs(error_x) > self.deadzone_x:
            cmd.angular.z = self.Kp_angular * float(error_x)
            cmd.angular.z = max(min(cmd.angular.z, self.max_angular_speed), -self.max_angular_speed)

        # 2. Distance Control (Linear X)
        current_depth = self.get_depth_at_pixel(self.obj_x, self.obj_y)

        if current_depth is not None:
            dist_error = current_depth - self.target_distance

            if abs(dist_error) > self.dist_tolerance:
                cmd.linear.x = self.Kp_linear * dist_error
                cmd.linear.x = max(min(cmd.linear.x, self.max_linear_speed), -self.max_linear_speed)
            else:
                cmd.linear.x = 0.0
        else:
            cmd.linear.x = 0.0

        self.cmd_vel_pub.publish(cmd)

        # Logging
        if not hasattr(self, '_log_tick'):
            self._log_tick = 0
        self._log_tick += 1
        if self._log_tick >= 20:
            dist_str = f"{current_depth:.2f}m" if current_depth else "Lost"
            self.get_logger().info(
                f"Tracking [{self.target_label}] | Dist: {dist_str} | "
                f"Cmd: v={cmd.linear.x:.2f}, w={cmd.angular.z:.2f}"
            )
            self._log_tick = 0


def main():
    rclpy.init()
    node = FingertipTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_vel_pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()