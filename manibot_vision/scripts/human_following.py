#!/usr/bin/env python3
"""
human_follower_tracker.py - Uses the proven parameters from object_following.py
Follows the nearest person, stops at 30cm dead zone.
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import numpy as np


class HumanFollowerTracker(Node):
    def __init__(self):
        super().__init__("human_following")
        self.bridge = CvBridge()

        # state
        self.obj_class = None
        self.obj_x = -1
        self.obj_y = -1
        self.depth_image = None
        self.last_detect_time = self.get_clock().now()

        # ── PARAMETERS (EXACTLY as in your working object_following.py) ──
        self.IMAGE_W = 640
        self.IMAGE_H = 480
        self.MAX_LINEAR = 0.3
        self.MAX_ANGULAR = 0.8          # same as working version
        self.DEAD_ZONE = 0.30

        self.KP_ANG = 0.006             # original working value
        self.KP_LIN = 1.2
        self.DEADZONE_PX = 15           # original working value

        self.DETECT_TIMEOUT = 1.5

        # fallback (not really used for person, but kept)
        self.AREA_STOP = 60000
        self.KP_AREA = 0.000004

        # ── ROS I/O ──────────────────────────────────────────────
        self.create_subscription(String, "/detected_object", self.obj_cb, 10)
        self.create_subscription(Image, "/camera/depth/image_raw", self.depth_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            f"HumanFollowerTracker ready – proven parameters (KP_ANG={self.KP_ANG})"
        )

    def obj_cb(self, msg):
        parts = msg.data.split(",")
        if len(parts) >= 3:
            self.obj_class = parts[0].lower()
            self.obj_x = int(parts[1])
            self.obj_y = int(parts[2])
            self.last_detect_time = self.get_clock().now()

    def depth_cb(self, msg):
        self.depth_image = self.bridge.imgmsg_to_cv2(msg, "passthrough")

    def _median_depth(self, x, y):
        if self.depth_image is None:
            return None
        h, w = self.depth_image.shape
        vals = []
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                nx, ny = x + dx, y + dy
                if 0 <= nx < w and 0 <= ny < h:
                    v = self.depth_image[ny, nx]
                    if not (np.isnan(v) or np.isinf(v) or v <= 0):
                        vals.append(v)
        if not vals:
            return None
        med = float(np.median(vals))
        return med / 1000.0 if med > 20 else med

    @staticmethod
    def _clamp(v, lo, hi):
        return max(lo, min(hi, v))

    def control_loop(self):
        cmd = Twist()

        dt = (self.get_clock().now() - self.last_detect_time).nanoseconds / 1e9
        if dt > self.DETECT_TIMEOUT or self.obj_class != "person":
            self.cmd_pub.publish(cmd)
            return

        # angular – same as working version
        err_x = self.obj_x - self.IMAGE_W // 2
        if abs(err_x) > self.DEADZONE_PX:
            cmd.angular.z = self._clamp(
                -self.KP_ANG * err_x, -self.MAX_ANGULAR, self.MAX_ANGULAR
            )

        # linear – approach until dead zone, then stop
        depth = self._median_depth(self.obj_x, self.obj_y)
        if depth is not None:
            if depth <= self.DEAD_ZONE:
                cmd.linear.x = 0.0
                # do NOT stop turning when close
            else:
                approach_speed = self.KP_LIN * (depth - self.DEAD_ZONE)
                cmd.linear.x = self._clamp(approach_speed, 0.05, self.MAX_LINEAR)

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = HumanFollowerTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
