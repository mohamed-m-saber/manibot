#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
import sys

# Constants for joystick axis and button mapping
# Use 'ros2 topic echo /joy' to determine the correct axis/button numbers
AXIS_LINEAR = 7  # D-pad vertical axis
AXIS_ANGULAR = 6 # D-pad horizontal axis

BUTTON_L2 = 8    # L2 button index
BUTTON_R2 = 9    # R2 button index

# Initial speed settings
BASE_SCALE_LINEAR = 0.3  
BASE_SCALE_ANGULAR = 1.6 

class JoystickTeleopNode(Node):
    def __init__(self):
        super().__init__('joystick_node')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        self.subscription_ = self.create_subscription(
            Joy,
            'joy',
            self.joy_callback,
            10
        )
        self.speed_scale = 1.0
        self.get_logger().info('Joystick Node has been started.')

    def joy_callback(self, msg):
        # Update speed scale based on L2 and R2 buttons
        if msg.buttons[BUTTON_R2] == 1:
            self.speed_scale = 2.0  # Fast mode
        elif msg.buttons[BUTTON_L2] == 1:
            self.speed_scale = 0.5  # Slow mode
        else:
            self.speed_scale = 1.0 # Normal mode

        twist = Twist()
        
        # Linear velocity (forward/backward) is controlled by the D-pad vertical axis
        twist.linear.x = msg.axes[AXIS_LINEAR] * BASE_SCALE_LINEAR * self.speed_scale
        
        # Angular velocity (turning) is controlled by the D-pad horizontal axis
        twist.angular.z = msg.axes[AXIS_ANGULAR] * BASE_SCALE_ANGULAR * self.speed_scale
        
        self.publisher_.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    joystick_teleop_node = JoystickTeleopNode()
    try:
        rclpy.spin(joystick_teleop_node)
    except KeyboardInterrupt:
        joystick_teleop_node.get_logger().info("Joystick node shut down.")
    finally:
        joystick_teleop_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
