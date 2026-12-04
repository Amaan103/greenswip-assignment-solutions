#!/usr/bin/env python3

import ast
import math
import yaml

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.task import Future

from geometry_msgs.msg import Point32, PolygonStamped, PoseStamped, TransformStamped
from nav2_msgs.action import FollowWaypoints
from nav_msgs.msg import Path
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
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
            self.cfg['planner_server']['ros__parameters']['GridBased'].get('plugin', 'UNKNOWN')
        )
        self.controller = (
            self.cfg['controller_server']['ros__parameters']['FollowPath'].get('plugin', 'UNKNOWN')
        )
        self.footprint_raw = (
            self.cfg['local_costmap']['local_costmap']['ros__parameters'].get('footprint', None)
        )

        self.get_logger().info(f'Active Planner: {self.planner}')
        self.get_logger().info(f'Active Controller: {self.controller}')
        self.get_logger().info(f'Active Footprint: {self.footprint_raw}')

        self.fp_pub = self.create_publisher(PolygonStamped, '/local_costmap/published_footprint', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/nav2_visual_markers', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/simulated_nav_pose', 10)
        self.plan_pub = self.create_publisher(Path, '/plan', 10)

        self.tf_broadcaster = TransformBroadcaster(self)
        self.static_tf_broadcaster = StaticTransformBroadcaster(self)
        map_odom = TransformStamped()
        map_odom.header.stamp = self.get_clock().now().to_msg()
        map_odom.header.frame_id = 'map'
        map_odom.child_frame_id = 'odom'
        map_odom.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(map_odom)

        self._action_server = ActionServer(
            self,
            FollowWaypoints,
            'follow_waypoints',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )

        self.timer = self.create_timer(0.1, self.publish_footprint)

        # Simulated robot pose (position + heading yaw) and cached RViz visuals.
        self.rx = 0.0
        self.ry = 0.0
        self.ryaw = 0.0
        self.latest_markers = None
        self.latest_path = None

    def publish_footprint(self):
        """Publish the configured rectangular footprint rotated by vehicle yaw and TF."""
        now = self.get_clock().now().to_msg()

        tf_msg = TransformStamped()
        tf_msg.header.frame_id = 'odom'
        tf_msg.child_frame_id = 'base_footprint'
        tf_msg.header.stamp = now
        tf_msg.transform.translation.x = self.rx
        tf_msg.transform.translation.y = self.ry
        tf_msg.transform.rotation.z = math.sin(self.ryaw / 2.0)
        tf_msg.transform.rotation.w = math.cos(self.ryaw / 2.0)
        self.tf_broadcaster.sendTransform(tf_msg)

        poly = PolygonStamped()
        poly.header.frame_id = 'map'
        poly.header.stamp = now

        if self.footprint_raw:
            points = ast.literal_eval(str(self.footprint_raw))
            cos_y = math.cos(self.ryaw)
            sin_y = math.sin(self.ryaw)

            for x, y in points:
                point = Point32()
                # Rotate local footprint corners by self.ryaw, then translate to (rx, ry).
                point.x = float(self.rx + float(x) * cos_y - float(y) * sin_y)
                point.y = float(self.ry + float(x) * sin_y + float(y) * cos_y)
                poly.polygon.points.append(point)

        self.fp_pub.publish(poly)

        # Re-publish cached waypoint markers & path so RViz2 always receives them even if opened late
        if self.latest_markers is not None:
            for m in self.latest_markers.markers:
                m.header.stamp = now
            self.marker_pub.publish(self.latest_markers)
        if self.latest_path is not None:
            self.latest_path.header.stamp = now
            self.plan_pub.publish(self.latest_path)

    def goal_callback(self, goal_request):
        """Accept incoming waypoint goals."""
        self.get_logger().info(f'Accepted {len(goal_request.poses)} waypoints.')
        return GoalResponse.ACCEPT

    def cancel_callback(self, _goal_handle):
        """Accept cancellation requests."""
        self.get_logger().warn('GOAL CANCELLED!')
        return CancelResponse.ACCEPT

    async def ros_sleep(self, seconds):
        """Cooperative wait using a ROS timer so executor processes cancel requests."""
        future = Future()

        def timer_callback():
            if not future.done():
                future.set_result(True)

        timer = self.create_timer(seconds, timer_callback)
        await future
        timer.cancel()
        self.destroy_timer(timer)

    async def execute_callback(self, goal_handle):
        """Simulate Ackermann-feasible execution of a FollowWaypoints goal."""
        poses = goal_handle.request.poses
        now = self.get_clock().now().to_msg()

        markers = MarkerArray()
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = now
        start = PoseStamped()
        start.header = path.header
        start.pose.position.x = self.rx
        start.pose.position.y = self.ry
        start.pose.orientation.w = 1.0
        path.poses.append(start)

        for i, pose_stamped in enumerate(poses):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = now
            marker.ns = 'waypoints'
            marker.id = i
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.scale.x = 0.35
            marker.scale.y = 0.35
            marker.scale.z = 0.35
            marker.color.a = 1.0
            marker.color.g = 1.0
            marker.pose = pose_stamped.pose
            markers.markers.append(marker)
            path.poses.append(pose_stamped)

        self.latest_markers = markers
        self.latest_path = path
        self.marker_pub.publish(markers)
        self.plan_pub.publish(path)

        feedback = FollowWaypoints.Feedback()
        result = FollowWaypoints.Result()
        speed = 0.5         # m/s forward speed
        min_radius = 1.2    # Ackermann minimum turning radius (m)
        max_omega = speed / min_radius
        dt = 0.1

        for idx, target in enumerate(poses):
            tx = target.pose.position.x
            ty = target.pose.position.y

            for _ in range(120):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.missed_waypoints = list(range(idx, len(poses)))
                    self.get_logger().warn(f'Halted at waypoint {idx + 1}.')
                    return result

                dx = tx - self.rx
                dy = ty - self.ry
                dist = math.hypot(dx, dy)
                if dist < 0.15:
                    break

                target_yaw = math.atan2(dy, dx)
                yaw_err = math.atan2(math.sin(target_yaw - self.ryaw), math.cos(target_yaw - self.ryaw))
                self.ryaw += max(-max_omega * dt, min(max_omega * dt, yaw_err))
                self.ryaw = math.atan2(math.sin(self.ryaw), math.cos(self.ryaw))

                step = min(speed * dt, dist)
                self.rx += step * math.cos(self.ryaw)
                self.ry += step * math.sin(self.ryaw)

                pose_msg = PoseStamped()
                pose_msg.header.frame_id = 'map'
                pose_msg.header.stamp = self.get_clock().now().to_msg()
                pose_msg.pose.position.x = self.rx
                pose_msg.pose.position.y = self.ry
                pose_msg.pose.position.z = 0.0
                pose_msg.pose.orientation.z = math.sin(self.ryaw / 2.0)
                pose_msg.pose.orientation.w = math.cos(self.ryaw / 2.0)
                self.pose_pub.publish(pose_msg)

                feedback.current_waypoint = idx
                goal_handle.publish_feedback(feedback)
                await self.ros_sleep(dt)

            self.get_logger().info(f'Reached waypoint {idx + 1}')

        goal_handle.succeed()
        result.missed_waypoints = []
        return result


def main(args=None):
    rclpy.init(args=args)
    node = MockNav2Server()

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
