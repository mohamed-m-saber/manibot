#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import numpy as np

class ColorTracker(Node):
    """
    Stabilized ROS 2 Node for color tracking.
    """

    def __init__(self):
        super().__init__('color_tracker')

        self.bridge = CvBridge()

        # State variables
        self.target_color = "stop"
        self.obj_color = None
        self.obj_x = -1
        self.obj_y = -1
        self.depth_image = None
        self.last_obj_time = self.get_clock().now()

        # --- Parameters (Tuned for Stability) ---
        self.image_width = 640
        self.image_height = 480
        
        # Control Gains (raised slightly for a quicker response)
        self.Kp_angular = 0.0045  # Faster turning response
        self.Kp_linear = 1.3      # Faster acceleration toward target distance
        
        # Thresholds 
        self.target_distance = 0.4   # Set to a safer default (0.4 meters / 40cm)
        self.deadzone_x = 15         # Widened slightly to prevent twitching
        self.dist_tolerance = 0.05   # 5cm tolerance to prevent stuttering
        
        # Speed Limits (Realistic caps for safety and camera tracking)
        self.max_linear_speed = 0.32 
        self.max_angular_speed = 2.2 
        
        # Timeout
        self.detection_timeout = 1.0 

        # --- ROS Communications ---
        self.create_subscription(String, '/tracking_command', self.cmd_cb, 10)
        self.create_subscription(String, '/detected_object', self.obj_cb, 10)
        self.create_subscription(Image, '/camera/depth/image_raw', self.depth_cb, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Control Loop Timer (30Hz - faster response)
        self.timer = self.create_timer(0.033, self.control_loop)

        self.get_logger().info("Color Tracker Stabilized Node Started")

    def cmd_cb(self, msg):
        self.target_color = msg.data.lower()
        self.get_logger().info(f"New Target Color: {self.target_color}")

    def obj_cb(self, msg):
        try:
            data = msg.data.split(',')
            if len(data) >= 3:
                self.obj_color = data[0].lower()
                self.obj_x = int(data[1])
                self.obj_y = int(data[2])
                self.last_obj_time = self.get_clock().now()
        except Exception as e:
            self.get_logger().error(f"Failed to parse object data: {e}")

    def depth_cb(self, msg):
        try:
            # 'passthrough' preserves 16UC1 (millimeters) or 32FC1 (meters)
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
            
            # **IMPORTANT:** Adjust this logic based on your camera driver.
            # If your depth image is in millimeters (common for RealSense/Kinect via standard ROS wrappers):
            if depth_val > 10.0:  # Assumes values > 10 are millimeters
                return float(depth_val) / 1000.0
            return float(depth_val)  # Already in meters
            
        except Exception:
            pass
        return None

    def control_loop(self):
        cmd = Twist()
        now = self.get_clock().now()
        
        if self.target_color == "stop":
            self.cmd_vel_pub.publish(cmd)
            return

        time_since_last_detect = (now - self.last_obj_time).nanoseconds / 1e9
        if time_since_last_detect > self.detection_timeout or self.obj_color != self.target_color:
            self.cmd_vel_pub.publish(cmd)
            return

        # 1. Rotation Control (Angular Z)
        center_x = self.image_width // 2
        error_x = center_x - self.obj_x  # Fixed sign: positive error means object is to the left
        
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
        if not hasattr(self, '_log_tick'): self._log_tick = 0
        self._log_tick += 1
        if self._log_tick >= 20: 
            dist_str = f"{current_depth:.2f}m" if current_depth else "Lost"
            self.get_logger().info(
                f"Tracking [{self.target_color}] | Dist: {dist_str} | "
                f"Cmd: v={cmd.linear.x:.2f}, w={cmd.angular.z:.2f}"
            )
            self._log_tick = 0

def main():
    rclpy.init()
    node = ColorTracker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_vel_pub.publish(Twist())
        node.destroy_node()
        rachel_shutdown = rclpy.ok()
        if rachel_shutdown:
            rclpy.shutdown()

if __name__ == '__main__':
    main()
