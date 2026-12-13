#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class ImuPublisherNode(Node):

    def __init__(self):
        super().__init__('imu_node')
        self.get_logger().info('Initializing IMUPublisherNode...')

        self.declare_parameter('frame_id', 'imu_Link')
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        
        # --- Define QoS profile for incoming IMU data (BEST_EFFORT to match serial_robot_node) ---
        qos_profile_imu_subscriber = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT, # serial_robot_node publishes with BEST_EFFORT
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscriber to raw IMU data from serial_robot_node
        self.imu_subscription = self.create_subscription(
            Imu,
            'robot/imu', # This topic comes from your serial_robot_node.py
            self.imu_callback, # Correctly referencing the method within this class
            qos_profile_imu_subscriber
        )
        self.get_logger().info('Subscribed to robot/imu topic.')

        # Publisher for the standardized IMU data (to '/imu/data')
        # Default QoS (RELIABLE) is usually fine for /imu/data as other nodes expect it.
        self.imu_republisher = self.create_publisher(Imu, 'imu/data', 10) 
        self.get_logger().info('Publishing to imu/data topic.')

        self.get_logger().info('IMU Publisher Node has started. Subscribing to robot/imu, publishing to imu/data.')

    # This method MUST be indented to be part of the ImuPublisherNode class
    def imu_callback(self, msg: Imu):
        # When an IMU message is received from serial_robot_node,
        # simply republish it to the standard topic name '/imu/data'.
        # Set the header frame_id to the configured value ('imu_Link').
        msg.header.frame_id = self.frame_id 
        self.imu_republisher.publish(msg)
        self.get_logger().debug(f"Republished IMU data to imu/data (Accel: {msg.linear_acceleration.x:.2f}, Orient.w: {msg.orientation.w:.2f})")

def main(args=None):
    rclpy.init(args=args)
    node = ImuPublisherNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("KeyboardInterrupt received, shutting down IMU Publisher node.")
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()

