#!/usr/bin/env python3
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool


class VisionControlNode(Node):
    def __init__(self):
        super().__init__('vision_control_node')
        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)
        self.declare_parameter('deadband', 0.05)        # fraction of half-width
        self.declare_parameter('steer_gain', 1.0)       # rad/s per unit error
        self.declare_parameter('turn_slowdown', 0.7)    # speed cut at full turn
        self.declare_parameter('min_speed_ratio', 0.1)
        self.declare_parameter('smoothing', 0.4)        # 0 = none, 1 = frozen
        self.declare_parameter('watchdog_timeout', 0.4)
        self.declare_parameter('min_blob_area', 500.0)

        self.max_lin = self.get_parameter('max_linear_vel').value
        self.max_ang = self.get_parameter('max_angular_vel').value
        self.deadband = self.get_parameter('deadband').value
        self.gain = self.get_parameter('steer_gain').value
        self.slowdown = self.get_parameter('turn_slowdown').value
        self.min_ratio = self.get_parameter('min_speed_ratio').value
        self.alpha = self.get_parameter('smoothing').value
        self.wd_timeout = self.get_parameter('watchdog_timeout').value
        self.min_area = self.get_parameter('min_blob_area').value

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Bool, '/manual_override', self.override_cb, 10)

        self.cap = cv2.VideoCapture(self.get_parameter('video_path').value)
        if not self.cap.isOpened():
            self.get_logger().error('Could not open video')

        self.override = False
        self.prev_ang = 0.0
        self.last_frame_time = self.get_clock().now()
        self.video_ended = False

        self.create_timer(1.0 / 30.0, self.process_frame)
        self.create_timer(0.02, self.watchdog)

    def publish_stop(self):
        self.cmd_pub.publish(Twist())  # explicit all-zero Twist

    def override_cb(self, msg):
        self.override = msg.data
        if self.override:
            self.prev_ang = 0.0
            self.publish_stop()
            self.get_logger().warn('Manual override ON: stopped')
        else:
            self.get_logger().info('Manual override OFF: autonomous resumed')

    def process_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            if not self.video_ended:
                self.video_ended = True
                self.get_logger().warn('Video ended: watchdog will stop vehicle')
            return

        # A frame arrived: feed the watchdog
        self.last_frame_time = self.get_clock().now()

        if self.override:
            self.publish_stop()
            return

        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, np.array([35, 60, 60]), np.array([85, 255, 255]))
        m = cv2.moments(mask)

        cmd = Twist()
        if m['m00'] / 255.0 > self.min_area:
            cx = m['m10'] / m['m00']
            error = (cx - w / 2.0) / (w / 2.0)   # -1 (left) .. +1 (right)

            if abs(error) < self.deadband:
                target_ang = 0.0
            else:
                target_ang = -self.gain * error   # right of center -> turn right (negative)
            target_ang = max(-self.max_ang, min(self.max_ang, target_ang))

            ang = self.alpha * self.prev_ang + (1.0 - self.alpha) * target_ang
            if target_ang == 0.0 and abs(ang) < 0.01:
                ang = 0.0
            self.prev_ang = ang

            ratio = max(self.min_ratio, 1.0 - self.slowdown * abs(ang) / self.max_ang)
            cmd.linear.x = self.max_lin * ratio
            cmd.angular.z = ang
        else:
            # Target lost: stop (safe default)
            self.prev_ang = 0.0

        self.cmd_pub.publish(cmd)

    def watchdog(self):
        elapsed = (self.get_clock().now() - self.last_frame_time).nanoseconds / 1e9
        if elapsed > self.wd_timeout:
            if not getattr(self, 'wd_logged', False):
                self.wd_logged = True
                self.get_logger().warn(
                    f'Watchdog fired: {elapsed:.3f} s since last frame')
            self.prev_ang = 0.0
            self.publish_stop()


def main():
    rclpy.init()
    node = VisionControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
