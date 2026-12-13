#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

class TrackingCommand(Node):
    def __init__(self):
        super().__init__('color_tracking_command')
        self.pub = self.create_publisher(String, '/tracking_command', 10)
        self.timer = self.create_timer(0.5, self.ask_user)

    def ask_user(self):
        cmd = input("Enter command [red/green/blue/stop]: ")
        self.pub.publish(String(data=cmd.lower()))

def main():
    rclpy.init()
    rclpy.spin(TrackingCommand())
    rclpy.shutdown()

if __name__ == '__main__':
    main()

