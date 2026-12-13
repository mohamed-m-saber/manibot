#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_msgs.msg import Int32MultiArray, Float32MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Quaternion
from sensor_msgs.msg import JointState
import math
import numpy as np
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

class EncoderOdomNode(Node):
    def __init__(self):
        super().__init__('encoders_node')

        self.declare_parameter('wheel_radius', 0.04)
        self.declare_parameter('wheel_separation_width', 0.242)
        self.declare_parameter('wheel_separation_length', 0.29)
        self.declare_parameter('encoder_resolution', 750.0)
        self.declare_parameter('gear_ratio', 1.0)

        self.wheel_radius = self.get_parameter('wheel_radius').get_parameter_value().double_value
        self.wheel_separation_width = self.get_parameter('wheel_separation_width').get_parameter_value().double_value
        self.wheel_separation_length = self.get_parameter('wheel_separation_length').get_parameter_value().double_value
        self.encoder_resolution = self.get_parameter('encoder_resolution').get_parameter_value().double_value
        self.gear_ratio = self.get_parameter('gear_ratio').get_parameter_value().double_value

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.last_time = self.get_clock().now()
        self.prev_encoder_ticks = [0, 0, 0, 0]
        self.first_callback = True
        self.joint_positions = [0.0, 0.0, 0.0, 0.0]

        qos_profile_sensor_data = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.odom_pub = self.create_publisher(Odometry, '/odom_raw', 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', qos_profile_sensor_data)
        self.encoder_rpms_pub = self.create_publisher(Float32MultiArray, 'robot/encoder_rpms', qos_profile_sensor_data)

        self.encoder_sub = self.create_subscription(
            Int32MultiArray,
            'robot/encoder_ticks',
            self.encoder_callback,
            qos_profile_sensor_data)

    def encoder_callback(self, msg):
        current_time = self.get_clock().now()
        encoder_ticks = msg.data

        if self.first_callback:
            self.prev_encoder_ticks = encoder_ticks
            self.last_time = current_time
            self.first_callback = False
            return

        dt = (current_time - self.last_time).nanoseconds / 1e9
        if dt == 0:
            return

        delta_ticks = [encoder_ticks[i] - self.prev_encoder_ticks[i] for i in range(4)]

        wheel_rpms = []
        for i in range(4):
            revolutions = delta_ticks[i] / (self.encoder_resolution * self.gear_ratio)
            rps = revolutions / dt if dt > 0 else 0.0
            rpm = rps * 60.0
            wheel_rpms.append(rpm)

        rpms_msg = Float32MultiArray()
        rpms_msg.data = [float(r) for r in wheel_rpms]
        self.encoder_rpms_pub.publish(rpms_msg)

        wheel_rotations_delta = [delta_ticks[i] / (self.encoder_resolution * self.gear_ratio) for i in range(4)]

        for i in range(4):
            self.joint_positions[i] += wheel_rotations_delta[i] * 2 * math.pi

        wheel_distances = [self.wheel_radius * 2 * math.pi * rot_delta for rot_delta in wheel_rotations_delta]
        wheel_velocities = [dist / dt for dist in wheel_distances]

#       v_left = (wheel_velocities[0] + wheel_velocities[2]) / 2.0
#       v_right = (wheel_velocities[1] + wheel_velocities[3]) / 2.0

#       v_x = (v_left + v_right) / 2.0
#       v_y = 0.0
#       omega = (v_right - v_left) / (self.wheel_separation_width)

        v_x = ( 1/4 ) * ( wheel_velocities[0] + wheel_velocities[2] + wheel_velocities[1] + wheel_velocities[3] )
        v_y = ( 1/4 ) * ( -wheel_velocities[0] + wheel_velocities[2] + wheel_velocities[1] - wheel_velocities[3] )
        omega = ( 1 / ( 4 * ( self.wheel_separation_width/2 + self.wheel_separation_length/2 ) ) ) *(wheel_velocities[0] + wheel_velocities[2] - wheel_velocities[1] - wheel_velocities[3])

#       self.wheel_radius
#       delta_theta = omega * dt
#       self.theta += delta_theta
#       self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        delta_x = ( v_x * math.cos(self.theta) - v_y * math.sin(self.theta) ) * dt
        delta_y = ( v_x * math.sin(self.theta) + v_y * math.cos(self.theta) ) * dt
        delta_theta = omega * dt

        self.x += delta_x
        self.y += delta_y
        self.theta += delta_theta
        self.theta = math.atan2(math.sin(self.theta), math.cos(self.theta))

        q = Quaternion()
        qx, qy, qz, qw = self.euler_to_quaternion(0, 0, self.theta)
        q.x = qx
        q.y = qy
        q.z = qz
        q.w = qw

        odom = Odometry()
        odom.header.stamp = current_time.to_msg()
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = q
        odom.twist.twist.linear.x = v_x
        odom.twist.twist.linear.y = v_y
        odom.twist.twist.angular.z = omega

        odom.pose.covariance = [
            0.001, 0.0, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.001, 0.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.1, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.001, 0.0, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.001, 0.0,
            0.0, 0.0, 0.0, 0.0, 0.0, 0.1
        ]
        odom.twist.covariance = odom.pose.covariance

        self.odom_pub.publish(odom)
        self.publish_joint_states(wheel_velocities)

        self.prev_encoder_ticks = encoder_ticks
        self.last_time = current_time

    def publish_joint_states(self, wheel_velocities):
        joint_state = JointState()
        joint_state.header.stamp = self.get_clock().now().to_msg()
        joint_state.name = ['fl_wheel_joint', 'fr_wheel_joint', 'rl_wheel_joint', 'rr_wheel_joint']
        joint_state.position = self.joint_positions
        joint_state.velocity = [vel / self.wheel_radius for vel in wheel_velocities]
        self.joint_pub.publish(joint_state)

    def euler_to_quaternion(self, roll, pitch, yaw):
        qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
        qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
        qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
        return [qx, qy, qz, qw]

def main(args=None):
    rclpy.init(args=args)
    node = EncoderOdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
