#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
import numpy as np
import math

class APFController(Node):
    def __init__(self):
        super().__init__('apf_controller')

        # === TUNABLE PARAMETERS ===
        self.declare_parameter('max_linear_speed', 0.35)
        self.declare_parameter('max_angular_speed', 1.2)
        self.declare_parameter('attraction_gain', 2.5)        # Strength of pull toward goal direction 2.5 
        self.declare_parameter('repulsion_gain', 0.4)         # Strength of push from obstacles 1.5
        self.declare_parameter('repulsion_distance', 0.8)     # Max distance for repulsion (m)
        self.declare_parameter('safety_margin', 0.15)          # Emergency slowdown/stop below this (m)
        self.declare_parameter('min_speed_factor', 0.2)       # Minimum speed when avoiding

        # Subscriptions
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.desired_vel_sub = self.create_subscription(Twist, '/desired_vel', self.desired_vel_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # State
        self.scan = None
        self.desired_twist = Twist()  # From Pure Pursuit

        # Send zero velocity on startup
        zero_twist = Twist()
        self.cmd_pub.publish(zero_twist)

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info('APF Local Avoidance Node started — smooth potential-field avoidance')

    def desired_vel_callback(self, msg):
        self.desired_twist = msg

    def scan_callback(self, msg):
        self.scan = msg

    def control_loop(self):
        if self.scan is None:
            return

        # Stop if Pure Pursuit isn't commanding motion
        if abs(self.desired_twist.linear.x) < 0.05:
            stop_twist = Twist()
            self.cmd_pub.publish(stop_twist)
            return

        ranges = np.array(self.scan.ranges)
        angles = np.linspace(self.scan.angle_min, self.scan.angle_max, len(ranges))
        ranges = np.nan_to_num(ranges, nan=10.0, posinf=10.0)

        repulsion_dist = self.get_parameter('repulsion_distance').value
        repulsion_gain = self.get_parameter('repulsion_gain').value
        attraction_gain = self.get_parameter('attraction_gain').value

        # Attractive force: direction from Pure Pursuit angular command
        # Use angular.z as desired heading change; amplify for stronger pull
        desired_heading = self.desired_twist.angular.z * attraction_gain
        fx_attr = math.cos(desired_heading) * attraction_gain
        fy_attr = math.sin(desired_heading) * attraction_gain

        # Repulsive forces from obstacles
        fx_rep = 0.0
        fy_rep = 0.0
        min_dist = float('inf')

        for r, ang in zip(ranges, angles):
            if r < repulsion_dist:
                min_dist = min(min_dist, r)
                # Repulsion inversely proportional to distance squared (stronger when close)
                strength = repulsion_gain * (1.0 / r - 1.0 / repulsion_dist) / (r ** 2)
                fx_rep += -strength * math.cos(ang)
                fy_rep += -strength * math.sin(ang)

        # Total force
        fx = fx_attr + fx_rep
        fy = fy_attr + fy_rep

        # Convert to velocity command
        twist = Twist()

        # Linear speed: reduce near obstacles
        speed_factor = 1.0
        if min_dist < repulsion_dist:
            speed_factor = max(self.get_parameter('min_speed_factor').value,
                               min_dist / repulsion_dist)

        # Emergency stop if too close
        if min_dist < self.get_parameter('safety_margin').value:
            twist.linear.x = 0.0
            twist.angular.z = self.get_parameter('max_angular_speed').value * 0.7  # spin to escape
            self.get_logger().warn(f"EMERGENCY: obstacle {min_dist:.2f}m ahead — stopping/spinning")
        else:
            twist.linear.x = self.get_parameter('max_linear_speed').value * speed_factor

            # Angular velocity from total force direction
            target_angle = math.atan2(fy, fx)
            twist.angular.z = np.clip(3.0 * target_angle,  # Gain for responsiveness
                                      -self.get_parameter('max_angular_speed').value,
                                      self.get_parameter('max_angular_speed').value)

        self.cmd_pub.publish(twist)

def main(args=None):
    rclpy.init(args=args)
    node = APFController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()