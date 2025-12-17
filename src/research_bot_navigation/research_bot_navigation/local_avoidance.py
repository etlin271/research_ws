#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
import numpy as np
import math

class LocalAvoidance(Node):
    def __init__(self):
        super().__init__('local_avoidance')

        # Parameters (easy to tune)
        self.declare_parameter('max_linear_speed', 0.4)
        self.declare_parameter('max_angular_speed', 1.5)
        self.declare_parameter('front_angle_threshold', 0.8)      # radians (~35° cone)
        self.declare_parameter('lookahead_distance', 2.0)         # m - detect obstacles ahead
        self.declare_parameter('emergency_stop_distance', 0.2)   # m
        self.declare_parameter('side_clearance', 0.15)           # m - minimum side distance
        self.declare_parameter('slowdown_distance', 3.0)         # start slowing earlier

        # Subscriptions
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)
        self.desired_vel_sub = self.create_subscription(Twist, '/desired_vel', self.desired_vel_callback, 10)

        # Publisher - FINAL safe velocity
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # State
        self.scan = None
        self.current_pose = None
        self.desired_twist = Twist()  # fallback to zero

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info('Local Avoidance Node started → publishing safe /cmd_vel')

    def pose_callback(self, msg):
        self.current_pose = msg.pose.pose

    def desired_vel_callback(self, msg):
        self.desired_twist = msg

    def scan_callback(self, msg):
        self.scan = msg

    def control_loop(self):
        if self.scan is None or self.current_pose is None:
            # No data yet → stop
            stop_twist = Twist()
            self.cmd_vel_pub.publish(stop_twist)
            return

        ranges = np.array(self.scan.ranges)
        angles = np.linspace(self.scan.angle_min, self.scan.angle_max, len(ranges))

        # Clean invalid readings
        ranges = np.nan_to_num(ranges, nan=10.0, posinf=10.0, neginf=0.0)

        front_mask = np.abs(angles) < self.get_parameter('front_angle_threshold').value
        left_mask = (angles > 0.3) & (angles < 2.0)
        right_mask = (angles < -0.3) & (angles > -2.0)

        min_front = np.min(ranges[front_mask]) if np.any(front_mask) else 10.0
        min_left = np.min(ranges[left_mask]) if np.any(left_mask) else 10.0
        min_right = np.min(ranges[right_mask]) if np.any(right_mask) else 10.0

        twist = Twist()

        # Emergency stop
        if min_front < self.get_parameter('emergency_stop_distance').value:
            self.get_logger().warn(f"EMERGENCY STOP: obstacle {min_front:.2f}m ahead!")
            self.cmd_vel_pub.publish(twist)
            return

        v_des = self.desired_twist.linear.x
        w_des = self.desired_twist.angular.z

        # Default: follow desired
        v_safe = v_des
        w_safe = w_des

        # Slow down gradually when approaching obstacle
        if min_front < self.get_parameter('slowdown_distance').value:
            slowdown_factor = min_front / self.get_parameter('slowdown_distance').value
            v_safe = v_des * max(0.3, slowdown_factor)

        # Obstacle directly ahead → reactive avoidance
        if min_front < self.get_parameter('lookahead_distance').value:
            v_safe = 0.15  # crawl speed

            # Choose clearer side
            if min_left > min_right + 0.2:
                w_safe = -self.get_parameter('max_angular_speed').value * 0.9  # turn left
                self.get_logger().info("Avoiding → turning LEFT")
            elif min_right > min_left + 0.2:
                w_safe = self.get_parameter('max_angular_speed').value * 0.9   # turn right
                self.get_logger().info("Avoiding → turning RIGHT")
            else:
                # both sides bad → spin in place
                w_safe = self.get_parameter('max_angular_speed').value if w_des > 0 else -self.get_parameter('max_angular_speed').value

        # Side clearance correction (avoid wall hugging)
        side_clearance = self.get_parameter('side_clearance').value
        if min_left < side_clearance:
            w_safe -= 0.8  # turn right
        if min_right < side_clearance:
            w_safe += 0.8  # turn left

        # Final limits
        max_v = self.get_parameter('max_linear_speed').value
        max_w = self.get_parameter('max_angular_speed').value
        twist.linear.x = max(0.0, min(v_safe, max_v))
        twist.angular.z = max(-max_w, min(w_safe, max_w))

        self.cmd_vel_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = LocalAvoidance()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()