#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String
from cube_msgs.action import SortCube          # ── NEW
import os
import yaml

# Waypoints are read from the SOURCE tree, so `robot savewp NAME` takes effect
# without a rebuild (falls back to the installed copy if src is missing).
SRC_WAYPOINTS = os.path.expanduser('~/manibot_ws/src/manibot_drivers/config/waypoints.yaml')
# Old list format: position in the list -> name
LIST_ORDER = ['loading_area', 'red', 'green', 'blue']


def load_waypoints(path):
    """Return {name: {x, y, qx, qy, qz, qw}}. Accepts the named format
        waypoints: {loading_area: {x: .., y: .., qx: .., ...}, red: {...}}
    and the old list format (loading_area, red, green, blue in that order)."""
    with open(path, 'r') as f:
        data = yaml.safe_load(f) or {}
    wps = data.get('waypoints') or {}
    if isinstance(wps, list):
        wps = {LIST_ORDER[i]: wp for i, wp in enumerate(wps) if i < len(LIST_ORDER)}
    return wps


class WaypointNavigator(Node):

    def __init__(self):

        super().__init__('waypoint_navigator')

        # ── Nav2 action client ────────────────────────────────────────────
        self._action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # ── NEW: SortCube client — sends place_<color> to arm on arrival ──
        self._sort_cube_client = ActionClient(self, SortCube, 'sort_cube')

        # Navigation state
        self.navigation_active = False

        # Store current color command
        self.current_color = None

        # Store last executed color (to avoid repeating)
        self.last_completed_color = None

        # Status publisher
        self.status_pub = self.create_publisher(String, '/status', 10)

        # Load waypoints (reloaded before every trip, see go_to_point)
        default_file = SRC_WAYPOINTS if os.path.exists(SRC_WAYPOINTS) else os.path.join(
            get_package_share_directory('manibot_drivers'), 'config', 'waypoints.yaml')
        self.declare_parameter('waypoints_file', default_file)
        self.waypoints_file = self.get_parameter('waypoints_file').value
        self.waypoints = load_waypoints(self.waypoints_file)

        self.get_logger().info(
            f"Loaded {len(self.waypoints)} waypoints from {self.waypoints_file}: "
            f"{', '.join(self.waypoints) or 'none'}")
        missing = [n for n in LIST_ORDER if n not in self.waypoints]
        if missing:
            self.get_logger().warn(f"Missing waypoints: {', '.join(missing)} "
                                   f"(record them on the laptop with: manibot waypoints)")

        # Subscribe to color topic (camera node publishes after arm picks)
        self.color_sub = self.create_subscription(
            String,
            '/color_name',
            self.color_callback,
            10
        )

    # ─────────────────────────────────────────────────────────────────────────

    def color_callback(self, msg):

        color = msg.data.lower()

        self.get_logger().info(f"Received color: {color}")

        # Ignore if robot is navigating
        if self.navigation_active:
            self.get_logger().warn("Robot still navigating, ignoring new command")
            return

        # Ignore if the same command already finished
        if color == self.last_completed_color:
            self.get_logger().info("Already reached this color target, waiting for new command")
            return

        if color in LIST_ORDER:
            self.current_color = color
            self.go_to_point(color)
        else:
            self.get_logger().warn(f"Unknown color: {color}")

    # ─────────────────────────────────────────────────────────────────────────

    def go_to_point(self, name):

        try:
            self.waypoints = load_waypoints(self.waypoints_file)   # pick up `robot savewp` changes
        except Exception as e:
            self.get_logger().error(f"Cannot read {self.waypoints_file}: {e}")
        if name not in self.waypoints:
            self.get_logger().error(
                f"No waypoint '{name}' in {self.waypoints_file} — record it on the laptop with: manibot waypoints")
            return

        wp = self.waypoints[name]

        # Wait until the Nav2 Action Server is available before sending a goal
        self._action_client.wait_for_server()

        goal_msg = NavigateToPose.Goal()

        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()

        goal_msg.pose.pose.position.x = wp['x']
        goal_msg.pose.pose.position.y = wp['y']
        goal_msg.pose.pose.position.z = 0.0

        goal_msg.pose.pose.orientation.x = wp['qx']
        goal_msg.pose.pose.orientation.y = wp['qy']
        goal_msg.pose.pose.orientation.z = wp['qz']
        goal_msg.pose.pose.orientation.w = wp['qw']

        self.get_logger().info(f"Sending robot to '{name}' ({wp['x']:.2f}, {wp['y']:.2f})")

        self.navigation_active = True

        send_goal_future = self._action_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self.goal_response_callback)

    # ─────────────────────────────────────────────────────────────────────────

    def goal_response_callback(self, future):

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().error("Goal rejected")
            self.navigation_active = False
            return

        self.get_logger().info("Goal accepted")

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    # ─────────────────────────────────────────────────────────────────────────

    def get_result_callback(self, future):

        result = future.result()

        if result.status == 4:

            self.get_logger().info(
                f"✅ Goal reached — color='{self.current_color}'"
            )

            # Publish status (existing behaviour)
            status_msg = String()
            status_msg.data = f"done_{self.current_color}"
            self.status_pub.publish(status_msg)
            self.get_logger().info(f"Published status: {status_msg.data}")

            # Save last completed color
            self.last_completed_color = self.current_color

            # ── NEW: trigger the arm to place the cube ────────────────────
            # Only for actual color drop zones, not loading_area
            if self.current_color in ('red', 'green', 'blue'):
                self._trigger_place(self.current_color)
            # ─────────────────────────────────────────────────────────────

        else:
            self.get_logger().warn(
                f"Navigation failed with status {result.status}"
            )

        # Robot is free to accept new navigation commands
        self.navigation_active = False

    # ═════════════════════════════════════════════════════════════════════════
    # NEW: send SortCube place_<color> to the arm
    # ═════════════════════════════════════════════════════════════════════════

    def _trigger_place(self, color: str):
        """
        Send SortCube goal with task_id='place_<color>' so the arm runs
        _execute_place() and releases the cube at the drop zone.
        """
        self.get_logger().info(f"🦾 Triggering arm place — color='{color}'")

        if not self._sort_cube_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error(
                "SortCube action server not available — place skipped!"
            )
            return

        goal = SortCube.Goal()
        goal.task_id = f"place_{color}"

        send_future = self._sort_cube_client.send_goal_async(
            goal,
            feedback_callback=self._place_feedback_cb
        )
        send_future.add_done_callback(self._place_goal_response_cb)

    def _place_feedback_cb(self, feedback_msg):
        self.get_logger().info(
            f"📣 [Place] {feedback_msg.feedback.status}"
        )

    def _place_goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error("❌ Place goal rejected by arm")
            return
        self.get_logger().info("Place goal accepted by arm")
        goal_handle.get_result_async().add_done_callback(self._place_result_cb)

    def _place_result_cb(self, future):
        result = future.result().result
        if result.success:
            self.get_logger().info(
                f"✅ Cube placed successfully: {result.message}"
            )
        else:
            self.get_logger().error(
                f"❌ Place failed: {result.message}"
            )


# ─────────────────────────────────────────────────────────────────────────────

def main(args=None):

    rclpy.init(args=args)

    navigator = WaypointNavigator()

    rclpy.spin(navigator)

    navigator.destroy_node()

    rclpy.shutdown()


if __name__ == '__main__':
    main()
