#!/usr/bin/env python3
"""
object_follower_tracker.py - Stable object following (fixed deadzone, anti-oscillation)
"""
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import numpy as np


class ObjectFollowerTracker(Node):
    def __init__(self):
        super().__init__("object_following")
        self.bridge = CvBridge()

        # state
        self.target_class = None
        self.obj_class = None
        self.obj_x = -1
        self.obj_y = -1
        self.obj_area = 0
        self.depth_image = None
        self.last_detect_time = self.get_clock().now()

        # ── CONSERVATIVE TUNING (fix first, then increase) ────────
        self.IMAGE_W = 640
        self.IMAGE_H = 480
        self.MAX_LINEAR = 0.25
        self.MAX_ANGULAR = 1.1           # slower max turn
        self.DEAD_ZONE = 0.30

        # Angular: moderate gain + proper deadzone
        self.KP_ANG = 0.048              # lower gain
        self.KP_LIN = 1.0
        self.DEADZONE_PX = 50            # ignore errors < 50px

        # Disable turning when object is close (prevents oscillation)
        self.ANGULAR_STOP_DIST = 0.6     # no turning if < 60cm

        self.DETECT_TIMEOUT = 1.5

        # fallback area thresholds
        self.AREA_STOP = 60000
        self.KP_AREA = 0.000004

        # ── ROS I/O ──────────────────────────────────────────────
        self.create_subscription(String, "/tracking/target_class", self.class_cb, 10)
        self.create_subscription(String, "/detected_object",       self.obj_cb,   10)
        self.create_subscription(Image,  "/camera/depth/image_raw",self.depth_cb, 10)
        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(
            "ObjectFollowerTracker STABLE – deadzone=50px, angular stop at 60cm"
        )

    def class_cb(self, msg):
        new_class = msg.data.strip().lower()
        if new_class != self.target_class:
            self.target_class = new_class
            self.get_logger().info(f"Now tracking → '{self.target_class}'")

    def obj_cb(self, msg):
        parts = msg.data.split(",")
        if len(parts) >= 3:
            self.obj_class = parts[0].lower()
            self.obj_x     = int(parts[1])
            self.obj_y     = int(parts[2])
            self.obj_area  = int(parts[3]) if len(parts) >= 4 else 0
            self.last_detect_time = self.get_clock().now()

    def depth_cb(self, msg):
        self.depth_image = self.bridge.imgmsg_to_cv2(msg, "passthrough")

    def _median_depth(self, x, y):
        if self.depth_image is None:
            return None
        h, w = self.depth_image.shape
        vals = []
        for dy in range(-3, 4):
            for dx in range(-3, 4):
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

        if not self.target_class:
            self.cmd_pub.publish(cmd)
            return

        dt = (self.get_clock().now() - self.last_detect_time).nanoseconds / 1e9
        if dt > self.DETECT_TIMEOUT:
            self.cmd_pub.publish(cmd)
            return

        if self.obj_class != self.target_class or self.obj_x == -1:
            self.cmd_pub.publish(cmd)
            return

        depth = self._median_depth(self.obj_x, self.obj_y)

        # ── Angular control with deadzone AND distance limit ─────
        err_x = self.obj_x - self.IMAGE_W // 2
        angular_allowed = True

        # Don't turn if object is too close (prevents oscillation)
        if depth is not None and depth < self.ANGULAR_STOP_DIST:
            angular_allowed = False

        # Only turn if error exceeds deadzone AND angular is allowed
        if angular_allowed and abs(err_x) > self.DEADZONE_PX:
            cmd.angular.z = self._clamp(
                -self.KP_ANG * err_x, -self.MAX_ANGULAR, self.MAX_ANGULAR
            )
        # else cmd.angular.z stays 0

        # ── Linear control ───────────────────────────────────────
        if depth is not None:
            if depth <= self.DEAD_ZONE:
                cmd.linear.x = 0.0
                # Also force angular stop when extremely close
                if depth < 0.25:
                    cmd.angular.z = 0.0
            else:
                approach_speed = self.KP_LIN * (depth - self.DEAD_ZONE)
                cmd.linear.x = self._clamp(approach_speed, 0.05, self.MAX_LINEAR)
        else:
            # Fallback using area
            if self.obj_area > 0:
                if self.obj_area >= self.AREA_STOP:
                    cmd.linear.x = 0.0
                    cmd.angular.z = 0.0
                else:
                    area_error = self.AREA_STOP - self.obj_area
                    cmd.linear.x = self._clamp(self.KP_AREA * area_error, 0.05, self.MAX_LINEAR)
            else:
                cmd.linear.x = 0.10

        self.cmd_pub.publish(cmd)


def main():
    rclpy.init()
    node = ObjectFollowerTracker()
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
