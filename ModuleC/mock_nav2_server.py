#!/usr/bin/env python3

import math
import ast
import yaml

import rclpy
from rclpy.task import Future
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse

from nav2_msgs.action import FollowWaypoints
from geometry_msgs.msg import PolygonStamped, Point32, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray


class MockNav2Server(Node):

    def __init__(self):
        super().__init__('mock_nav2_server')

        # Load the Nav2 parameter snippet.
        self.declare_parameter(
            'params_file',
            'nav2_params_snippet.yaml'
        )

        params_path = self.get_parameter('params_file').value

        with open(params_path, 'r') as f:
            self.cfg = yaml.safe_load(f)

        # Read planner, controller, and footprint configuration.
        self.planner = (
            self.cfg['planner_server']['ros__parameters']
            ['GridBased'].get('plugin', 'UNKNOWN')
        )

        self.controller = (
            self.cfg['controller_server']['ros__parameters']
            ['FollowPath'].get('plugin', 'UNKNOWN')
        )

        self.footprint_raw = (
            self.cfg['local_costmap']['local_costmap']
            ['ros__parameters'].get('footprint', None)
        )

        self.get_logger().info(
            f'Active Planner: {self.planner}'
        )

        self.get_logger().info(
            f'Active Controller: {self.controller}'
        )

        self.get_logger().info(
            f'Active Footprint: {self.footprint_raw}'
        )

        # Publishers.
        self.fp_pub = self.create_publisher(
            PolygonStamped,
            '/local_costmap/published_footprint',
            10
        )

        self.marker_pub = self.create_publisher(
            MarkerArray,
            '/nav2_visual_markers',
            10
        )

        self.pose_pub = self.create_publisher(
            PoseStamped,
            '/simulated_nav_pose',
            10
        )

        # FollowWaypoints action server.
        self._action_server = ActionServer(
            self,
            FollowWaypoints,
            'follow_waypoints',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback
        )

        # Publish the footprint periodically.
        self.timer = self.create_timer(
            0.2,
            self.publish_footprint
        )

        # Simulated robot position.
        self.rx = 0.0
        self.ry = 0.0

    def publish_footprint(self):
        """Publish the configured rectangular footprint."""

        poly = PolygonStamped()

        poly.header.frame_id = 'map'
        poly.header.stamp = self.get_clock().now().to_msg()

        if self.footprint_raw:
            points = ast.literal_eval(
                str(self.footprint_raw)
            )

            for x, y in points:
                point = Point32()

                # Translate footprint with robot position.
                point.x = float(x) + self.rx
                point.y = float(y) + self.ry

                poly.polygon.points.append(point)

        self.fp_pub.publish(poly)

    def goal_callback(self, goal_request):
        """Accept incoming waypoint goals."""

        self.get_logger().info(
            f'Accepted {len(goal_request.poses)} waypoints.'
        )

        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        """Accept cancellation requests."""

        self.get_logger().warn(
            'GOAL CANCELLED'
        )

        return CancelResponse.ACCEPT

    async def ros_sleep(self, seconds):
        """
        Cooperative wait using a ROS timer.

        This allows the ROS executor to process cancellation
        requests while the simulated robot is moving.
        """

        future = Future()

        def timer_callback():
            if not future.done():
                future.set_result(True)

        timer = self.create_timer(
            seconds,
            timer_callback
        )

        await future

        timer.cancel()
        self.destroy_timer(timer)

    async def execute_callback(self, goal_handle):
        """Simulate execution of a FollowWaypoints goal."""

        poses = goal_handle.request.poses

        # Create waypoint visualization markers.
        markers = MarkerArray()

        for i, pose_stamped in enumerate(poses):
            marker = Marker()

            marker.header.frame_id = 'map'
            marker.header.stamp = (
                self.get_clock().now().to_msg()
            )

            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD

            marker.scale.x = 0.25
            marker.scale.y = 0.25
            marker.scale.z = 0.25

            marker.color.a = 1.0
            marker.color.g = 1.0

            marker.pose = pose_stamped.pose

            markers.markers.append(marker)

        self.marker_pub.publish(markers)

        # Execute each waypoint sequentially.
        for idx, target in enumerate(poses):

            tx = target.pose.position.x
            ty = target.pose.position.y

            # Simulate movement toward the target.
            for _ in range(25):

                # Check for cancellation.
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()

                    return FollowWaypoints.Result()

                # Update simulated position.
                self.rx += (tx - self.rx) * 0.15
                self.ry += (ty - self.ry) * 0.15

                # Publish simulated robot pose.
                pose_msg = PoseStamped()

                pose_msg.header.frame_id = 'map'
                pose_msg.header.stamp = (
                    self.get_clock().now().to_msg()
                )

                pose_msg.pose.position.x = self.rx
                pose_msg.pose.position.y = self.ry
                pose_msg.pose.position.z = 0.0

                # Calculate heading toward the waypoint.
                yaw = math.atan2(
                    ty - self.ry,
                    tx - self.rx
                )

                # Convert yaw to a planar quaternion.
                pose_msg.pose.orientation.x = 0.0
                pose_msg.pose.orientation.y = 0.0
                pose_msg.pose.orientation.z = math.sin(
                    yaw / 2.0
                )
                pose_msg.pose.orientation.w = math.cos(
                    yaw / 2.0
                )

                self.pose_pub.publish(pose_msg)

                # Allow executor to process cancellation.
                await self.ros_sleep(0.1)

            self.get_logger().info(
                f'Reached waypoint {idx + 1}'
            )

        # Mark the action as successful.
        goal_handle.succeed()

        return FollowWaypoints.Result()


def main(args=None):

    rclpy.init(args=args)

    node = MockNav2Server()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
