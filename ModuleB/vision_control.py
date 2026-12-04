#!/usr/bin/env python3
import csv
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class VisionControlNode(Node):
    def __init__(self):
        super().__init__("vision_control_node")

        self.declare_parameter("video_path", "sample_path.mp4")
        self.declare_parameter("max_linear_vel", 0.2)
        self.declare_parameter("max_angular_vel", 1.0)
        self.declare_parameter("kp", 1.2)
        self.declare_parameter("deadband", 0.05)
        self.declare_parameter("smoothing_alpha", 0.25)
        self.declare_parameter("target_area_threshold", 500)
        self.declare_parameter("watchdog_timeout", 0.50)

        self.base_dir = Path(__file__).resolve().parent
        video_path = Path(self.get_parameter("video_path").value)
        if not video_path.is_absolute():
            video_path = self.base_dir / video_path

        self.max_linear_vel = float(self.get_parameter("max_linear_vel").value)
        self.max_angular_vel = float(self.get_parameter("max_angular_vel").value)
        self.kp = float(self.get_parameter("kp").value)
        self.deadband = float(self.get_parameter("deadband").value)
        self.alpha = float(self.get_parameter("smoothing_alpha").value)
        self.area_threshold = int(self.get_parameter("target_area_threshold").value)
        self.watchdog_timeout = float(self.get_parameter("watchdog_timeout").value)

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.override_sub = self.create_subscription(
            Bool, "/manual_override", self.manual_override_callback, 10
        )
        self.pause_sub = self.create_subscription(
            Bool, "/test_pause_frames", self.pause_frames_callback, 10
        )

        self.manual_override_active = False
        self.frames_paused = False
        self.watchdog_stopped = False
        self.eof_reached = False
        self.destroyed = False
        self.frame_count = 0
        self.smoothed_error = 0.0
        self.last_frame_time = time.monotonic()
        self.last_status_log_time = 0.0
        self.last_lost_log_time = 0.0

        self.cap = cv2.VideoCapture(str(video_path))
        if not self.cap.isOpened():
            raise RuntimeError(f"Could not open video file: {video_path}")

        log_dir = self.base_dir / "evidence" / "control_experiment"
        log_dir.mkdir(parents=True, exist_ok=True)
        self.csv_file = open(log_dir / "controller_log.csv", "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow(
            [
                "timestamp",
                "frame",
                "detected",
                "centroid_x",
                "error_px",
                "normalized_error",
                "smoothed_error",
                "control_error",
                "linear_velocity",
                "angular_velocity",
            ]
        )

        self.frame_timer = self.create_timer(1.0 / 30.0, self.process_frame)
        self.watchdog_timer = self.create_timer(0.01, self.watchdog_callback)

        self.get_logger().info("Vision control node started.")

    def publish_stop(self):
        if not self.destroyed and rclpy.ok():
            self.cmd_pub.publish(Twist())

    def manual_override_callback(self, msg):
        self.manual_override_active = bool(msg.data)

        if self.manual_override_active:
            self.publish_stop()
            self.get_logger().warn("Manual override enabled. Robot stopped.")
        else:
            self.get_logger().info(
                "Manual override disabled. Autonomous control resumed."
            )

    def pause_frames_callback(self, msg):
        self.frames_paused = bool(msg.data)
        if self.frames_paused:
            self.get_logger().warn(
                "Test frame pause enabled. Watchdog will stop the robot if frames remain paused."
            )
        else:
            self.get_logger().info("Test frame pause disabled. Frame processing resumed.")

    def watchdog_callback(self):
        if self.destroyed:
            return

        elapsed = time.monotonic() - self.last_frame_time
        if elapsed >= self.watchdog_timeout and not self.watchdog_stopped:
            self.publish_stop()
            self.watchdog_stopped = True
            self.get_logger().error(
                f"Watchdog timeout after {elapsed:.2f}s without frames. Stopping robot."
            )
            if self.eof_reached:
                self.watchdog_timer.cancel()

    def process_frame(self):
        if self.destroyed or self.eof_reached or self.frames_paused:
            return

        ret, frame = self.cap.read()
        if not ret:
            self.eof_reached = True
            self.get_logger().info(
                "Video ended. Waiting for the frame watchdog to stop the robot."
            )
            self.frame_timer.cancel()
            return

        self.last_frame_time = time.monotonic()
        if self.watchdog_stopped:
            self.watchdog_stopped = False
            self.get_logger().info("Frame updates restored. Watchdog recovered.")

        self.frame_count += 1
        height, width = frame.shape[:2]

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower_green = np.array([35, 60, 60], dtype=np.uint8)
        upper_green = np.array([85, 255, 255], dtype=np.uint8)
        mask = cv2.inRange(hsv, lower_green, upper_green)

        area = cv2.countNonZero(mask)
        moments = cv2.moments(mask, binaryImage=True)

        cmd = Twist()
        detected = area > self.area_threshold
        centroid_x = ""
        error_px = ""
        normalized_error = ""
        control_error = 0.0

        if detected and moments["m00"] > 0:
            centroid_x = int(moments["m10"] / moments["m00"])
            error_px = centroid_x - (width // 2)
            normalized_error = error_px / (width / 2.0)
            normalized_error = float(np.clip(normalized_error, -1.0, 1.0))

            self.smoothed_error = (
                self.alpha * normalized_error
                + (1.0 - self.alpha) * self.smoothed_error
            )

            control_error = self.smoothed_error
            if abs(control_error) < self.deadband:
                control_error = 0.0

            angular = -self.kp * control_error
            cmd.angular.z = float(
                np.clip(angular, -self.max_angular_vel, self.max_angular_vel)
            )

            speed_factor = max(0.25, 1.0 - 0.7 * abs(control_error))
            cmd.linear.x = float(
                np.clip(
                    self.max_linear_vel * speed_factor,
                    0.0,
                    self.max_linear_vel,
                )
            )

        else:
            self.smoothed_error = 0.0
            now = time.monotonic()
            if now - self.last_lost_log_time >= 1.0:
                self.get_logger().warn("Target not detected.")
                self.last_lost_log_time = now

        if self.manual_override_active or self.watchdog_stopped:
            cmd = Twist()

        self.cmd_pub.publish(cmd)

        self.csv_writer.writerow(
            [
                time.time(),
                self.frame_count,
                int(detected),
                centroid_x,
                error_px,
                normalized_error,
                self.smoothed_error,
                control_error,
                cmd.linear.x,
                cmd.angular.z,
            ]
        )
        self.csv_file.flush()

        now = time.monotonic()
        if now - self.last_status_log_time >= 0.5:
            if detected:
                self.get_logger().info(
                    f"Frame {self.frame_count}: x={centroid_x}, "
                    f"error={normalized_error:.3f}, "
                    f"linear={cmd.linear.x:.3f}, "
                    f"angular={cmd.angular.z:.3f}"
                )
            self.last_status_log_time = now

    def destroy_node(self):
        if self.destroyed:
            return

        self.destroyed = True
        self.frame_timer.cancel()
        self.watchdog_timer.cancel()

        if rclpy.ok():
            self.cmd_pub.publish(Twist())

        if self.cap is not None:
            self.cap.release()

        if self.csv_file is not None:
            self.csv_file.flush()
            self.csv_file.close()

        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None

    try:
        node = VisionControlNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()

