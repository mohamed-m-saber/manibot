#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32MultiArray, Float32MultiArray
import time
import math

class PIDController:
    def __init__(self, kp, ki, kd):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.prev_error = 0.0
        self.integral = 0.0
        self.last_time = None

    def compute(self, desired, actual, dt):
        if dt <= 0:
            return 0.0
        error = desired - actual
        self.integral += error * dt
        max_integral = 100.0
        self.integral = max(-max_integral, min(max_integral, self.integral))
        derivative = (error - self.prev_error) / dt
        output = (self.kp * error) + (self.ki * self.integral) + (self.kd * derivative)
        self.prev_error = error
        return output

    def reset(self):
        self.prev_error = 0.0
        self.integral = 0.0
        self.last_time = None

class MotorControlNode(Node):
    def __init__(self):
        super().__init__("PID_node")

        self.declare_parameter("kp_fl", 0.322347278057333); self.kp_fl = self.get_parameter("kp_fl").get_parameter_value().double_value
        self.declare_parameter("ki_fl", 8.05868195143331); self.ki_fl = self.get_parameter("ki_fl").get_parameter_value().double_value
        self.declare_parameter("kd_fl", 0.00322347278057332); self.kd_fl = self.get_parameter("kd_fl").get_parameter_value().double_value

        self.declare_parameter("kp_fr", 0.322347278057333); self.kp_fr = self.get_parameter("kp_fr").get_parameter_value().double_value
        self.declare_parameter("ki_fr", 8.05868195143331); self.ki_fr = self.get_parameter("ki_fr").get_parameter_value().double_value
        self.declare_parameter("kd_fr", 0.00322347278057332); self.kd_fr = self.get_parameter("kd_fr").get_parameter_value().double_value

        self.declare_parameter("kp_rl", 0.324506181478466); self.kp_rl = self.get_parameter("kp_rl").get_parameter_value().double_value
        self.declare_parameter("ki_rl", 8.11265453696165); self.ki_rl = self.get_parameter("ki_rl").get_parameter_value().double_value
        self.declare_parameter("kd_rl", 0.0032450681478466); self.kd_rl = self.get_parameter("kd_rl").get_parameter_value().double_value

        self.declare_parameter("kp_rr", 0.652313769227436); self.kp_rr = self.get_parameter("kp_rr").get_parameter_value().double_value
        self.declare_parameter("ki_rr", 8.14549258153689); self.ki_rr = self.get_parameter("ki_rr").get_parameter_value().double_value
        self.declare_parameter("kd_rr", 0.00978807835193398); self.kd_rr = self.get_parameter("kd_rr").get_parameter_value().double_value

        self.declare_parameter("wheel_radius", 0.04); self.wheel_radius = self.get_parameter("wheel_radius").get_parameter_value().double_value
        self.declare_parameter("wheel_separation_width", 0.242); self.wheel_separation_width = self.get_parameter("wheel_separation_width").get_parameter_value().double_value
        self.declare_parameter("wheel_separation_length", 0.29); self.wheel_separation_length = self.get_parameter("wheel_separation_length").get_parameter_value().double_value
        self.declare_parameter("max_pwm", 255); self.max_pwm = self.get_parameter("max_pwm").get_parameter_value().integer_value
        self.declare_parameter('encoder_resolution', 750.0)
        self.declare_parameter("min_pwm_threshold", 25); self.min_pwm_threshold = self.get_parameter("min_pwm_threshold").get_parameter_value().integer_value

        self.pid_fl = PIDController(self.kp_fl, self.ki_fl, self.kd_fl)
        self.pid_fr = PIDController(self.kp_fr, self.ki_fr, self.kd_fr)
        self.pid_rl = PIDController(self.kp_rl, self.ki_rl, self.kd_rl)
        self.pid_rr = PIDController(self.kp_rr, self.ki_rr, self.kd_rr)

        self.desired_linear_x = 0.0
        self.desired_angular_z = 0.0
        self.desired_linear_y = 0.0
        self.last_cmd_vel_time = self.get_clock().now()

        self.current_actual_rpms = {"fl": 0.0, "fr": 0.0, "rl": 0.0, "rr": 0.0}

        qos_reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10)
        qos_best_effort = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=10)

        self.cmd_vel_subscriber = self.create_subscription(Twist, 'cmd_vel_nav', self.cmd_vel_callback, qos_reliable)
        self.encoder_rpm_subscriber = self.create_subscription(Float32MultiArray, 'robot/encoder_rpms', self.encoder_rpm_callback, qos_best_effort)
        self.motor_commands_publisher = self.create_publisher(Int32MultiArray, 'robot/motor_commands', qos_reliable)

        self.control_period = 0.02
        self.control_timer = self.create_timer(self.control_period, self.control_loop_callback)

    def update_pid_parameters_from_ros_params(self):
        self.kp_fl = self.get_parameter("kp_fl").get_parameter_value().double_value
        self.ki_fl = self.get_parameter("ki_fl").get_parameter_value().double_value
        self.kd_fl = self.get_parameter("kd_fl").get_parameter_value().double_value
        self.pid_fl.kp, self.pid_fl.ki, self.pid_fl.kd = self.kp_fl, self.ki_fl, self.kd_fl

        self.kp_fr = self.get_parameter("kp_fr").get_parameter_value().double_value
        self.ki_fr = self.get_parameter("ki_fr").get_parameter_value().double_value
        self.kd_fr = self.get_parameter("kd_fr").get_parameter_value().double_value
        self.pid_fr.kp, self.pid_fr.ki, self.pid_fr.kd = self.kp_fr, self.ki_fr, self.kd_fr

        self.kp_rl = self.get_parameter("kp_rl").get_parameter_value().double_value
        self.ki_rl = self.get_parameter("ki_rl").get_parameter_value().double_value
        self.kd_rl = self.get_parameter("kd_rl").get_parameter_value().double_value
        self.pid_rl.kp, self.pid_rl.ki, self.pid_rl.kd = self.kp_rl, self.ki_rl, self.kd_rl

        self.kp_rr = self.get_parameter("kp_rr").get_parameter_value().double_value
        self.ki_rr = self.get_parameter("ki_rr").get_parameter_value().double_value
        self.kd_rr = self.get_parameter("kd_rr").get_parameter_value().double_value
        self.pid_rr.kp, self.pid_rr.ki, self.pid_rr.kd = self.kp_rr, self.ki_rr, self.kd_rr

        self.min_pwm_threshold = self.get_parameter("min_pwm_threshold").get_parameter_value().integer_value

    def cmd_vel_callback(self, msg: Twist):
        self.desired_linear_x = msg.linear.x
        self.desired_linear_y = msg.linear.y
        self.desired_angular_z = msg.angular.z
        self.last_cmd_vel_time = self.get_clock().now()

    def encoder_rpm_callback(self, msg: Float32MultiArray):
        if len(msg.data) >= 4:
            self.current_actual_rpms['fl'] = msg.data[0]
            self.current_actual_rpms['fr'] = msg.data[1]
            self.current_actual_rpms['rl'] = msg.data[2]
            self.current_actual_rpms['rr'] = msg.data[3]

    def control_loop_callback(self):
        self.update_pid_parameters_from_ros_params()
        dt = self.control_period

        output_pwm = [0, 0, 0, 0]
        desired_wheel_rpms = {"fl": 0.0, "fr": 0.0, "rl": 0.0, "rr": 0.0}
        wheel_names = ["fl", "fr", "rl", "rr"]
        actual_wheel_rpms = self.current_actual_rpms

        desired_angular_fl_rad_s = ( 1/ self.wheel_radius) * (self.desired_linear_x - self.desired_linear_y - ( self.wheel_separation_width/2 + self.wheel_separation_length/2 ) * self.desired_angular_z )
        desired_angular_fr_rad_s = ( 1/ self.wheel_radius) * (self.desired_linear_x + self.desired_linear_y + ( self.wheel_separation_width/2 + self.wheel_separation_length/2 ) * self.desired_angular_z )
        desired_angular_rl_rad_s = ( 1/ self.wheel_radius) * (self.desired_linear_x + self.desired_linear_y - ( self.wheel_separation_width/2 + self.wheel_separation_length/2 ) * self.desired_angular_z )
        desired_angular_rr_rad_s = ( 1/ self.wheel_radius) * (self.desired_linear_x - self.desired_linear_y + ( self.wheel_separation_width/2 + self.wheel_separation_length/2 ) * self.desired_angular_z )

        desired_wheel_rpms["fl"] = (desired_angular_fl_rad_s * 60.0) / (2 * math.pi)
        desired_wheel_rpms["fr"] = (desired_angular_fr_rad_s * 60.0) / (2 * math.pi)
        desired_wheel_rpms["rl"] = (desired_angular_rl_rad_s * 60.0) / (2 * math.pi)
        desired_wheel_rpms["rr"] = (desired_angular_rr_rad_s * 60.0) / (2 * math.pi)

        output_pwm = [0] * 4
        for i, wheel in enumerate(wheel_names):
            pid = getattr(self, f"pid_{wheel}")
            desired = desired_wheel_rpms[wheel]
            actual = self.current_actual_rpms.get(wheel, 0.0)

            if abs(desired) < 0.01 and abs(actual) < 0.01:
                pid.reset()

            pwm = pid.compute(desired, actual, dt)

            if 0 < abs(pwm) < self.min_pwm_threshold and abs(desired)>0.01:
                pwm = math.copysign(self.min_pwm_threshold, pwm)

            if pid.ki != 0:
                if pwm > self.max_pwm:
                    pid.integral -= (pwm - self.max_pwm) * dt / pid.ki
                elif pwm < -self.max_pwm:
                    pid.integral -= (pwm + self.max_pwm) * dt / pid.ki

            pwm = max(-self.max_pwm, min(self.max_pwm, pwm))
            output_pwm[i] = int(pwm)

        motor_cmd_msg = Int32MultiArray()
        motor_cmd_msg.data = output_pwm
        self.motor_commands_publisher.publish(motor_cmd_msg)

def main(args=None):
    rclpy.init(args=args)
    motor_control_node = MotorControlNode()
    try:
        rclpy.spin(motor_control_node)
    except KeyboardInterrupt:
        pass
    finally:
        zero_pwm_msg = Int32MultiArray()
        zero_pwm_msg.data = [0, 0, 0, 0]
        motor_control_node.motor_commands_publisher.publish(zero_pwm_msg)
        time.sleep(0.1)
        motor_control_node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
