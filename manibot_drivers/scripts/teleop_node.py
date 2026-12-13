#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import sys
import select
import tty
import termios

msg = """
Reading from the keyboard!
---------------------------
Moving around:
   q    w    e
   a    s    d
   z    x    c

w/x : increase/decrease linear speed
a/d : increase/decrease angular speed
s   : stop (linear and angular)

anything else : stop

CTRL-C to quit
"""

moveBindings = {
    'w': (1, 0), 'x': (-1, 0),
    'a': (0, 1), 'd': (0, -1),
    's': (0, 0)
}

speedBindings = {
    'q': (1.1, 1.1), 'e': (1.1, .9),
    'z': (0.9, 0.9), 'c': (0.9, 1.1),
}

class SimpleTeleopNode(Node):
    def __init__(self):
        super().__init__('teleop_node')
        self.publisher_ = self.create_publisher(Twist, 'cmd_vel', 10)
        self.settings = self.saveTerminalSettings()
        self.linear_speed = 0.25
        self.angular_speed = 1.6

        self.get_logger().info(msg)
        self.get_logger().info("Current linear speed: {:.2f}, angular speed: {:.2f}".format(self.linear_speed, self.angular_speed))
        
        # Start a timer to publish Twist messages
        self.timer = self.create_timer(0.01, self.publish_twist_from_key)
        self.x = 0.0 # linear x
        self.th = 0.0 # angular z

    def saveTerminalSettings(self):
        return termios.tcgetattr(sys.stdin)

    def restoreTerminalSettings(self, old_settings):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

    def getKey(self):
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], 0.1)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        self.restoreTerminalSettings(self.settings)
        return key

    def publish_twist_from_key(self):
        key = self.getKey()
        
        if key in moveBindings.keys():
            self.x = moveBindings[key][0]
            self.th = moveBindings[key][1]
        elif key in speedBindings.keys():
            self.linear_speed *= speedBindings[key][0]
            self.angular_speed *= speedBindings[key][1]
            self.get_logger().info("Current linear speed: {:.2f}, angular speed: {:.2f}".format(self.linear_speed, self.angular_speed))
            self.x = 0.0 # Reset movement after speed change
            self.th = 0.0
        else:
            self.x = 0.0
            self.th = 0.0
            if (key == '\x03'): # Ctrl+C
                raise KeyboardInterrupt

        twist = Twist()
        twist.linear.x = self.x * self.linear_speed
        twist.angular.z = self.th * self.angular_speed
        self.publisher_.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    teleop_node = SimpleTeleopNode()
    try:
        rclpy.spin(teleop_node)
    except KeyboardInterrupt:
        teleop_node.get_logger().info("Teleop node shut down.")
    finally:
        teleop_node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

