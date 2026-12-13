#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
from tf_transformations import euler_from_quaternion
import re
from collections import deque
import math
import time

# --- Configuration Constants ---
LINEAR_SPEED_LIMIT = 0.25  # m/s
ANGULAR_SPEED_LIMIT = 0.5  # rad/s
DEFAULT_MOVE_DISTANCE = 0.5 # meters (used if no distance is specified)
QUEUE_CHECK_RATE = 20.0    # Hz

class CommandParser:
    """
    Handles the translation of raw text into structured commands.
    Updated to handle simple commands without explicit values.
    """
    def __init__(self):
        # Regex pattern to identify commands
        # Matches: (action) (optional value) (optional unit) (direction)
        self.pattern = re.compile(
            r'(?P<action>move|turn|rotate)\s*'
            r'(?:(?P<value>\d+)\s*(?P<unit>deg|cm|meter|m|rad|s)\s*)?'
            r'(?P<direction>left|right|forward|backward|ahead|back)?',
            re.IGNORECASE
        )

    def parse(self, text):
        """
        Parses the input text and returns a list of command dictionaries.
        """
        # Pre-processing: normalize text and split multi-commands
        text = text.lower().replace(' and ', ';').replace(',', ';')
        segments = text.split(';')
        
        structured_commands = []
        
        for segment in segments:
            segment = segment.strip()
            if not segment: continue
            
            match = self.pattern.search(segment)
            if match:
                data = match.groupdict()
                
                # Normalize directions
                direction = data['direction']
                if direction in ['ahead']: direction = 'forward'
                if direction in ['back']: direction = 'backward'
                
                # Determine command type and value
                action = data['action']
                value = int(data['value']) if data['value'] else 0
                unit = data['unit'] if data['unit'] else 'default'
                
                cmd = {
                    'type': 'move',
                    'value': value,
                    'unit': unit,
                    'direction': direction
                }
                
                # Logic to determine if it's a turn or a move
                if unit in ['deg', 'rad'] or action in ['turn', 'rotate']:
                    cmd['type'] = 'turn'
                    if not value:
                        # Default turn angle if none specified (e.g., turn left)
                        cmd['value'] = 90 
                        cmd['unit'] = 'deg'
                else:
                    cmd['type'] = 'move'
                    if not value:
                        # Default move distance if none specified (e.g., move forward)
                        cmd['value'] = DEFAULT_MOVE_DISTANCE
                        cmd['unit'] = 'm'
                
                structured_commands.append(cmd)
            else:
                print(f"[PARSER] Warning: Could not understand segment '{segment}'")
                
        return structured_commands

class CommandExecutorNode(Node):
    def __init__(self):
        super().__init__('qr_executor')
        
        # ROS2 Publishers and Subscribers
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(String, '/robot/command_string', self.command_callback, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, 10)
        
        # State Variables
        self.parser = CommandParser()
        self.command_queue = deque()
        self.current_yaw = 0.0
        self.odom_received = False # Track if we have received any odom data
        self.is_executing = False
        self.current_command = None
        
        # Timer for continuous execution loop
        self.timer = self.create_timer(1.0 / QUEUE_CHECK_RATE, self.execute_loop)
        
        self.get_logger().info("Command Executor Node Started.")

    # --- Odometry Callback ---
    def odom_callback(self, msg):
        """
        Updates the robot's current yaw from the /odom topic.
        """
        self.odom_received = True
        orientation_q = msg.pose.pose.orientation
        orientation_list = [orientation_q.x, orientation_q.y, orientation_q.z, orientation_q.w]
        (_, _, self.current_yaw) = euler_from_quaternion(orientation_list)

    # --- Command String Callback ---
    def command_callback(self, msg):
        """
        Receives the raw command string from the QR detector and queues the actions.
        """
        # --- FIX: Prevent command spamming ---
        # If we are already executing a command, ignore new incoming commands 
        # unless they are different from the current one (optional) or just wait until finished.
        if self.is_executing:
            return

        self.get_logger().info(f"Received QR Command: {msg.data}")
        
        # Clear the queue for the new set of commands
        self.command_queue.clear() 
        
        structured_commands = self.parser.parse(msg.data)
        for cmd in structured_commands:
            self.command_queue.append(cmd)
            self.get_logger().info(f"Queued: {cmd}")
            
        if self.command_queue:
            self.is_executing = True
            self.get_logger().info("Starting command execution loop.")

    # --- Execution Loop ---
    def execute_loop(self):
        """
        Main loop to process the command queue.
        """
        if not self.is_executing:
            return
            
        if not self.odom_received:
            self.get_logger().warning("Waiting for /odom data before starting execution...", throttle_duration_sec=2.0)
            return

        if self.current_command is None:
            if self.command_queue:
                self.current_command = self.command_queue.popleft()
                self.get_logger().info(f"Dequeued new command: {self.current_command}")
                
                if self.current_command['type'] == 'turn':
                    self.start_turn_command(self.current_command)
                elif self.current_command['type'] == 'move':
                    self.start_move_command(self.current_command)
            else:
                # Queue is empty, stop execution
                self.is_executing = False
                self.stop_robot()
                self.get_logger().info("Execution finished. Robot stopped.")
                return
        
        # --- Standard ROS2 Velocity Publishing ---
        # We publish a Twist message with linear.x for forward/backward 
        # and angular.z for left/right rotation.
        twist = Twist()
        if self.current_command['type'] == 'turn':
            twist.angular.z = self.angular_velocity
            twist.linear.x = 0.0
        elif self.current_command['type'] == 'move':
            twist.angular.z = 0.0
            if self.current_command['direction'] == 'forward':
                twist.linear.x = LINEAR_SPEED_LIMIT
            elif self.current_command['direction'] == 'backward':
                twist.linear.x = -LINEAR_SPEED_LIMIT
        
        self.cmd_vel_pub.publish(twist)
        
        # Continue execution of the current command
        if self.current_command['type'] == 'turn':
            self.monitor_turn_command()
        elif self.current_command['type'] == 'move':
            self.monitor_move_command()

    # --- Turn Command Logic ---
    def start_turn_command(self, cmd):
        """
        Initializes the parameters for a precise turn using odometry.
        """
        angle_deg = cmd['value']
        angle_rad = math.radians(angle_deg)
        
        # Determine the sign for the angular velocity and target
        # ROS2 Standard (REP 103): Positive Z is Counter-Clockwise (Left)
        if cmd['direction'] == 'left':
            self.angular_velocity = ANGULAR_SPEED_LIMIT # Positive for Left
            target_yaw = self.current_yaw + angle_rad
        elif cmd['direction'] == 'right':
            self.angular_velocity = -ANGULAR_SPEED_LIMIT # Negative for Right
            target_yaw = self.current_yaw - angle_rad
        else:
            self.get_logger().error(f"Invalid turn direction: {cmd['direction']}")
            self.current_command = None
            return

        # Normalize target yaw to [-pi, pi]
        self.target_yaw = math.atan2(math.sin(target_yaw), math.cos(target_yaw))
        self.get_logger().info(f"Current Yaw: {math.degrees(self.current_yaw):.2f} deg. Target Yaw: {math.degrees(self.target_yaw):.2f} deg.")
        
        # Publish the initial angular velocity
        twist = Twist()
        twist.angular.z = self.angular_velocity
        self.cmd_vel_pub.publish(twist)

    def monitor_turn_command(self):
        """
        Monitors the current yaw and stops the robot when the target is reached.
        """
        # Calculate the difference between current and target yaw
        yaw_diff = self.target_yaw - self.current_yaw
        
        # Normalize the difference to [-pi, pi]
        yaw_diff = math.atan2(math.sin(yaw_diff), math.cos(yaw_diff))
        
        # Check if the robot has passed the target (sign change in yaw_diff)
        # For a left turn (positive velocity), we stop when yaw_diff becomes negative or very small.
        # For a right turn (negative velocity), we stop when yaw_diff becomes positive or very small.
        
        # Tolerance for stopping
        TOLERANCE = math.radians(2) # 2 degrees tolerance
        
        # Logic: Stop when the difference between target and current is small
        # We use the absolute difference to handle both directions
        if abs(yaw_diff) <= TOLERANCE:
            self.get_logger().info(f"Turn {self.current_command['direction'].capitalize()} Complete. Final Yaw: {math.degrees(self.current_yaw):.2f} deg.")
            self.stop_and_finish_command()

    # --- Move Command Logic ---
    def start_move_command(self, cmd):
        """
        Initializes a linear movement command.
        For simplicity, we use a fixed duration based on the default distance and speed.
        A more complex implementation would use odometry for distance tracking.
        """
        distance = cmd['value']
        
        if distance == 0:
            # Use default distance if none was specified in the QR code
            distance = DEFAULT_MOVE_DISTANCE
            
        # Calculate duration based on distance and speed limit
        self.move_duration = distance / LINEAR_SPEED_LIMIT
        self.move_start_time = self.get_clock().now().nanoseconds / 1e9
        
        # Set linear velocity
        twist = Twist()
        if cmd['direction'] == 'forward':
            twist.linear.x = LINEAR_SPEED_LIMIT
        elif cmd['direction'] == 'backward':
            twist.linear.x = -LINEAR_SPEED_LIMIT
        
        self.cmd_vel_pub.publish(twist)
        self.get_logger().info(f"Moving {cmd['direction']} for {self.move_duration:.2f} seconds.")

    def monitor_move_command(self):
        """
        Monitors the elapsed time and stops the robot when the duration is reached.
        """
        elapsed_time = (self.get_clock().now().nanoseconds / 1e9) - self.move_start_time
        
        if elapsed_time >= self.move_duration:
            self.get_logger().info(f"Move Complete. Elapsed time: {elapsed_time:.2f} seconds.")
            self.stop_and_finish_command()

    # --- Utility Functions ---
    def stop_robot(self):
        """
        Publishes a zero velocity command to stop the robot.
        """
        twist = Twist()
        self.cmd_vel_pub.publish(twist)

    def stop_and_finish_command(self):
        """
        Stops the robot and clears the current command to move to the next one.
        """
        self.stop_robot()
        self.current_command = None
        # Add a small delay to ensure the robot fully stops before the next command
        time.sleep(0.1) 

def main(args=None):
    rclpy.init(args=args)
    executor_node = CommandExecutorNode()
    rclpy.spin(executor_node)
    executor_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
