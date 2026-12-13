#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Int32MultiArray
from sensor_msgs.msg import Imu
from builtin_interfaces.msg import Time

import serial
import threading
import time as py_time

class SerialRobotNode(Node):
    def __init__(self):
        super().__init__('serial_robot_node')

        # --- Serial Port Configuration ---
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('baud_rate', 115200)
        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.baud_rate = self.get_parameter('baud_rate').get_parameter_value().integer_value

        self.serial_connection = None
        self.is_connected = False
        self.connect_to_arduino()

        # --- Publishers ---
        qos_profile_encoders = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.encoder_publisher = self.create_publisher(Int32MultiArray, 'robot/encoder_ticks', qos_profile_encoders)

        qos_profile_imu = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.imu_publisher = self.create_publisher(Imu, 'robot/imu', qos_profile_imu)

        # --- Subscriber ---
        qos_profile_motor_cmds = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.motor_command_subscriber = self.create_subscription(Int32MultiArray, 'robot/motor_commands', self.motor_command_callback, qos_profile_motor_cmds)

        # --- Serial Read Thread ---
        self.serial_read_thread = threading.Thread(target=self.read_serial_data, daemon=True)
        self.serial_read_thread.start()

        # --- Heartbeat Timer ---
        self.last_command_time = self.get_clock().now()
        self.heartbeat_timer = self.create_timer(0.1, self.heartbeat_callback)

    def connect_to_arduino(self):
        try:
            self.serial_connection = serial.Serial(self.serial_port, self.baud_rate, timeout=0.01)
            self.is_connected = True
            py_time.sleep(2)
            self.serial_connection.flushInput()
        except serial.SerialException:
            self.is_connected = False
            self.serial_connection = None

    def get_time_msg(self):
        ros_time = self.get_clock().now().to_msg()
        time_msg = Time()
        time_msg.sec = ros_time.sec
        time_msg.nanosec = ros_time.nanosec
        return time_msg

    def motor_command_callback(self, msg: Int32MultiArray):
        self.last_command_time = self.get_clock().now()
        if self.is_connected and self.serial_connection:
            if len(msg.data) >= 4:
                command_string = f"MOT:{msg.data[0]},{msg.data[1]},{msg.data[2]},{msg.data[3]}\n"
                try:
                    self.serial_connection.write(command_string.encode('utf-8'))
                except serial.SerialException:
                    self.is_connected = False
                    self.serial_connection = None
        else:
            self.connect_to_arduino()

    def heartbeat_callback(self):
        if (self.get_clock().now() - self.last_command_time).nanoseconds / 1e9 > 0.5:
            zero_pwm_msg = Int32MultiArray()
            zero_pwm_msg.data = [0, 0, 0, 0]
            self.motor_command_callback(zero_pwm_msg)
            self.last_command_time = self.get_clock().now()

    def read_serial_data(self):
        while rclpy.ok():
            if not self.is_connected or not self.serial_connection:
                py_time.sleep(1)
                self.connect_to_arduino()
                continue

            try:
                if self.serial_connection.in_waiting > 0:
                    line = self.serial_connection.readline().decode('utf-8').strip()
                    if line.startswith("ENC_ticks:"):
                        self.process_encoder_data(line)
                    elif line.startswith("imu_data:"):
                        self.process_imu_data(line)
            except (serial.SerialException, UnicodeDecodeError, Exception):
                self.is_connected = False
                self.serial_connection = None
            py_time.sleep(0.001)

    def process_encoder_data(self, data_string):
        try:
            prefix = "ENC_ticks:"
            parts = data_string[len(prefix):].split(',')
            if len(parts) == 4:
                parsed_data = [int(p.strip()) for p in parts if p.strip()]
                msg = Int32MultiArray()
                msg.data = parsed_data
                self.encoder_publisher.publish(msg)
        except:
            pass

    def process_imu_data(self, data_string):
        try:
            prefix = "imu_data:"
            parts = data_string[len(prefix):].split(',')
            if len(parts) == 10:
                msg = Imu()
                msg.header.stamp = self.get_time_msg()
                msg.header.frame_id = 'imu_link'

                msg.linear_acceleration.x = float(parts[0])
                msg.linear_acceleration.y = float(parts[1])
                msg.linear_acceleration.z = float(parts[2])
                msg.linear_acceleration_covariance[0] = 0.01
                msg.linear_acceleration_covariance[4] = 0.01
                msg.linear_acceleration_covariance[8] = 0.01

                msg.angular_velocity.x = float(parts[3])
                msg.angular_velocity.y = float(parts[4])
                msg.angular_velocity.z = float(parts[5])
                msg.angular_velocity_covariance[0] = 0.01
                msg.angular_velocity_covariance[4] = 0.01
                msg.angular_velocity_covariance[8] = 0.01

                msg.orientation.x = float(parts[6])
                msg.orientation.y = float(parts[7])
                msg.orientation.z = float(parts[8])
                msg.orientation.w = float(parts[9])
                msg.orientation_covariance[0] = 0.01
                msg.orientation_covariance[4] = 0.01
                msg.orientation_covariance[8] = 0.01

                self.imu_publisher.publish(msg)
        except:
            pass

    def on_shutdown(self):
        zero_pwm_msg = Int32MultiArray()
        zero_pwm_msg.data = [0, 0, 0, 0]
        self.motor_command_callback(zero_pwm_msg)
        py_time.sleep(0.1)
        if self.serial_connection and self.is_connected:
            self.serial_connection.close()


def main(args=None):
    rclpy.init(args=args)
    node = SerialRobotNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.on_shutdown()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
