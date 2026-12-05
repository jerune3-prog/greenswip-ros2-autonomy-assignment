#!/usr/bin/env python3
"""Module B: Vision-based target tracking and safe velocity controller."""

import math
import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


class VisionControlNode(Node):
    def __init__(self):
        super().__init__('vision_control_node')

        # Required parameters (preserving starter parameter names & defaults)
        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)

        # Control tuning & safety parameters
        self.declare_parameter('deadband_px', 20.0)
        self.declare_parameter('kp_angular', 1.2)
        self.declare_parameter('kd_angular', 0.12)
        self.declare_parameter('angular_smoothing_alpha', 0.35)
        self.declare_parameter('max_angular_step', 0.12)
        self.declare_parameter('turn_slowdown_factor', 0.75)
        self.declare_parameter('min_turn_speed_scale', 0.25)
        self.declare_parameter('watchdog_timeout', 0.45)
        self.declare_parameter('publish_debug_image', True)

        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)
        self.deadband_px = float(self.get_parameter('deadband_px').value)
        self.kp_angular = float(self.get_parameter('kp_angular').value)
        self.kd_angular = float(self.get_parameter('kd_angular').value)
        self.alpha = float(self.get_parameter('angular_smoothing_alpha').value)
        self.max_angular_step = float(self.get_parameter('max_angular_step').value)
        self.turn_slowdown_factor = float(self.get_parameter('turn_slowdown_factor').value)
        self.min_turn_speed_scale = float(self.get_parameter('min_turn_speed_scale').value)
        self.watchdog_timeout = float(self.get_parameter('watchdog_timeout').value)
        self.publish_debug_image = bool(self.get_parameter('publish_debug_image').value)

        # Publishers & subscribers
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.debug_img_pub = self.create_publisher(Image, '/vision/debug_image', 10)
        self.override_sub = self.create_subscription(
            Bool, '/manual_override', self.manual_override_callback, 10
        )

        # Controller state
        self.manual_override = False
        self.video_ended = False
        self.watchdog_triggered = False
        self.prev_norm_error = 0.0
        self.smoothed_angular = 0.0
        self.smoothed_linear = 0.0
        self.dt = 1.0 / 30.0
        self.last_frame_time = self.get_clock().now()

        # Video source
        video_path = self.get_parameter('video_path').value
        self.cap = cv2.VideoCapture(video_path)
        if not self.cap.isOpened():
            self.get_logger().error(f'Failed to open video source: {video_path}')
        else:
            self.get_logger().info(f'Opened video source: {video_path}')

        # Timers: 30 Hz frame processing + 20 Hz safety watchdog
        self.timer = self.create_timer(self.dt, self.process_frame)
        self.watchdog_timer = self.create_timer(0.05, self.watchdog_check)

    def publish_stop(self):
        """Publish explicit zero Twist command."""
        if not rclpy.ok():
            return
        stop_cmd = Twist()
        stop_cmd.linear.x = 0.0
        stop_cmd.angular.z = 0.0
        try:
            self.cmd_pub.publish(stop_cmd)
        except RCLError:
            pass

    def reset_controller_state(self):
        """Reset filter and derivative history to prevent spikes on resume."""
        self.prev_norm_error = 0.0
        self.smoothed_angular = 0.0
        self.smoothed_linear = 0.0

    def manual_override_callback(self, msg: Bool):
        """Immediately halt robot when manual override is True."""
        was_overridden = self.manual_override
        self.manual_override = bool(msg.data)
        if self.manual_override:
            self.reset_controller_state()
            self.publish_stop()
            if not was_overridden:
                self.get_logger().warn(
                    'MANUAL OVERRIDE ACTIVE (True) — robot halted immediately, ignoring autonomous commands.'
                )
        elif was_overridden:
            self.reset_controller_state()
            self.get_logger().info(
                'Manual override released (False) — resuming autonomous vision control.'
            )

    def watchdog_check(self):
        """Enforce 0.5-second safety stop if frames stop arriving or video ends."""
        elapsed = (self.get_clock().now() - self.last_frame_time).nanoseconds / 1e9
        if elapsed >= self.watchdog_timeout:
            self.reset_controller_state()
            self.publish_stop()
            if not self.watchdog_triggered:
                self.watchdog_triggered = True
                self.get_logger().warn(
                    f'Safety watchdog triggered ({elapsed:.2f}s without frames) — robot stopped.'
                )

    def compute_control(self, cx: float, frame_width: int) -> tuple[float, float, float]:
        """Compute damped angular velocity and turn-modulated linear velocity."""
        center_x = frame_width / 2.0
        error_px = cx - center_x

        # Deadband around image center to eliminate steering jitter/oscillation
        if abs(error_px) <= self.deadband_px:
            effective_error = 0.0
        else:
            effective_error = math.copysign(abs(error_px) - self.deadband_px, error_px)

        denom = max(1.0, center_x - self.deadband_px)
        norm_error = max(-1.0, min(1.0, effective_error / denom))

        # PD steering control (negative sign: target on right -> turn right -> negative angular.z)
        d_error = (norm_error - self.prev_norm_error) / self.dt
        self.prev_norm_error = norm_error
        target_angular = -(self.kp_angular * norm_error + self.kd_angular * d_error)
        target_angular = max(-self.max_angular_vel, min(self.max_angular_vel, target_angular))

        # Smooth angular velocity via EMA low-pass filter + slew-rate limiter
        filtered_angular = self.alpha * target_angular + (1.0 - self.alpha) * self.smoothed_angular
        delta_w = filtered_angular - self.smoothed_angular
        if abs(delta_w) > self.max_angular_step:
            filtered_angular = self.smoothed_angular + math.copysign(self.max_angular_step, delta_w)
        self.smoothed_angular = max(
            -self.max_angular_vel, min(self.max_angular_vel, filtered_angular)
        )

        # Reduce forward speed proportionally during sharp turns
        turn_ratio = abs(self.smoothed_angular) / max(1e-6, self.max_angular_vel)
        speed_scale = max(self.min_turn_speed_scale, 1.0 - self.turn_slowdown_factor * turn_ratio)
        target_linear = self.max_linear_vel * speed_scale
        self.smoothed_linear = 0.4 * target_linear + 0.6 * self.smoothed_linear
        self.smoothed_linear = max(0.0, min(self.max_linear_vel, self.smoothed_linear))

        return self.smoothed_linear, self.smoothed_angular, error_px

    def publish_debug_frame(self, frame, cx, cy, error_px, cmd: Twist):
        """Publish annotated BGR debug frame as sensor_msgs/Image without cv_bridge."""
        if not self.publish_debug_image:
            return
        vis = frame.copy()
        h, w, _ = vis.shape
        mid_x = w // 2
        db = int(self.deadband_px)

        # Draw center line and deadband zone
        cv2.line(vis, (mid_x, 0), (mid_x, h), (255, 255, 255), 1)
        cv2.line(vis, (mid_x - db, 0), (mid_x - db, h), (200, 200, 0), 1)
        cv2.line(vis, (mid_x + db, 0), (mid_x + db, h), (200, 200, 0), 1)

        if cx is not None and cy is not None:
            cv2.circle(vis, (int(cx), int(cy)), 8, (0, 0, 255), -1)
            cv2.line(vis, (mid_x, int(cy)), (int(cx), int(cy)), (0, 255, 255), 2)

        status = 'OVERRIDE' if self.manual_override else ('WATCHDOG' if self.watchdog_triggered else 'AUTO')
        cv2.putText(
            vis,
            f'{status} | lin:{cmd.linear.x:.2f} ang:{cmd.angular.z:.2f} err:{error_px:.1f}px',
            (10, 28),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (0, 255, 0) if status == 'AUTO' else (0, 0, 255),
            2,
        )

        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'camera_link'
        msg.height = h
        msg.width = w
        msg.encoding = 'bgr8'
        msg.is_bigendian = False
        msg.step = w * 3
        msg.data = vis.tobytes()
        self.debug_img_pub.publish(msg)

    def process_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            if not self.video_ended:
                self.video_ended = True
                self.get_logger().info(
                    'Video stream ended — awaiting 0.5s safety watchdog halt.'
                )
            return

        # Valid frame received: refresh watchdog timestamp
        self.last_frame_time = self.get_clock().now()
        self.watchdog_triggered = False

        # Ignore autonomous commands while manual override is active
        if self.manual_override:
            self.publish_stop()
            return

        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([35, 60, 60]), np.array([85, 255, 255]))

        # Clean minor noise speckles without altering centroid accuracy
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)

        moments = cv2.moments(mask)
        cmd = Twist()
        cx, cy, error_px = None, None, 0.0

        if moments['m00'] > 500:
            cx = moments['m10'] / moments['m00']
            cy = moments['m01'] / moments['m00']
            lin_x, ang_z, error_px = self.compute_control(cx, w)
            cmd.linear.x = lin_x
            cmd.angular.z = ang_z
        else:
            # Target lost: stop cleanly
            self.reset_controller_state()
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

        if not rclpy.ok():
            return
        try:
            self.cmd_pub.publish(cmd)
            self.publish_debug_frame(frame, cx, cy, error_px, cmd)
        except RCLError:
            pass

    def destroy_node(self):
        if rclpy.ok():
            try:
                self.publish_stop()
            except Exception:
                pass
        if hasattr(self, 'cap') and self.cap is not None:
            self.cap.release()
        super().destroy_node()


def main():
    rclpy.init()
    node = VisionControlNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RCLError:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
