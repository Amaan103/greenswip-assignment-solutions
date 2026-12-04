#!/usr/bin/env python3

import math
import rclpy
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult


def make_waypoint(x: float, y: float, yaw: float) -> PoseStamped:
    """Create a waypoint in the map coordinate frame with explicit heading."""
    pose = PoseStamped()
    pose.header.frame_id = "map"
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = 0.0
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


def main():
    rclpy.init()

    navigator = BasicNavigator()
    pause_state = {"requested": False}

    def pause_callback(msg: Bool):
        previous = pause_state["requested"]
        pause_state["requested"] = msg.data

        # Log only on the transition from False to True.
        if msg.data and not previous:
            navigator.get_logger().warn(
                "/pause_nav is TRUE: cancellation requested."
            )

    # Attach the subscription to BasicNavigator so its task loop
    # processes the callback while navigation is running.
    navigator.create_subscription(
        Bool,
        "/pause_nav",
        pause_callback,
        10,
    )

    # Smooth 3-waypoint mission spaced >= 2.0 m apart to respect the 1.2 m Ackermann turning radius.
    waypoints = [
        make_waypoint(2.0, 0.0, 0.0),
        make_waypoint(4.0, 2.0, math.pi / 2.0),
        make_waypoint(2.0, 4.0, math.pi),
    ]

    navigator.get_logger().info(
        "Starting waypoint mission: 3 waypoints in frame 'map'."
    )

    navigator.followWaypoints(waypoints)

    cancel_sent = False
    last_wp = -1

    while not navigator.isTaskComplete():
        if pause_state["requested"] and not cancel_sent:
            navigator.get_logger().warn(
                "Sending cancellation request for the active waypoint task."
            )
            navigator.cancelTask()
            cancel_sent = True

        fb = navigator.getFeedback()
        if fb is not None and fb.current_waypoint != last_wp:
            last_wp = fb.current_waypoint
            navigator.get_logger().info(
                f"Executing waypoint {last_wp + 1}/{len(waypoints)}"
            )

    result = navigator.getResult()

    if result == TaskResult.SUCCEEDED:
        navigator.get_logger().info("Waypoint mission succeeded.")
    elif result == TaskResult.CANCELED:
        navigator.get_logger().warn("Waypoint mission was canceled.")
    elif result == TaskResult.FAILED:
        navigator.get_logger().error("Waypoint mission failed.")
    else:
        navigator.get_logger().warn(
            f"Waypoint mission returned an unexpected result: {result}"
        )

    navigator.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == "__main__":
    main()
