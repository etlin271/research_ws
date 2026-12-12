#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
import numpy as np
import math

class APFController(Node):
    def __init__(self):
        super().__init__('apf_controller')

        # === PARAMETERS ===
        self.declare_parameter('max_linear_speed', 0.2)
        self.declare_parameter('max_angular_speed', 1.5)  #0.9
        self.declare_parameter('attraction_gain', 0.2) # 0.1
        self.declare_parameter('repulsion_gain', 1.2) # 0.6
        self.declare_parameter('repulsion_distance', 0.35) # 0.8
        self.declare_parameter('safety_margin', 0.15)
        self.declare_parameter('min_speed_factor', 0.2)

        # Remappable cmd_vel topic (for real robot diff drive controller)
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value

        # Subscriptions
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.desired_vel_sub = self.create_subscription(TwistStamped, '/desired_vel', self.desired_vel_callback, 10)

        # Publisher — now on remappable topic
        self.cmd_pub = self.create_publisher(TwistStamped, cmd_vel_topic, 10)

        # State
        self.scan = None
        self.desired_twist = None

        # Zero velocity on startup
        zero_twist_msg = TwistStamped()
        zero_twist_msg.header.stamp = self.get_clock().now().to_msg()
        zero_twist_msg.header.frame_id = "base_link"
        self.cmd_pub.publish(zero_twist_msg)

        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info(f'APF Controller started — publishing final cmd_vel to {cmd_vel_topic}')

    def desired_vel_callback(self, msg):
        self.desired_twist = msg

    def scan_callback(self, msg):
        self.scan = msg

    def control_loop(self):
        if self.scan is None or self.desired_twist is None:
            return

        if abs(self.desired_twist.twist.linear.x) < 0.05:
            stop_twist_msg = TwistStamped()
            stop_twist_msg.header.stamp = self.get_clock().now().to_msg()
            stop_twist_msg.header.frame_id = "base_link"
            self.cmd_pub.publish(stop_twist_msg)
            return

        ranges = np.array(self.scan.ranges)
        angles = np.linspace(self.scan.angle_min, self.scan.angle_max, len(ranges))
        ranges = np.nan_to_num(ranges, nan=10.0, posinf=10.0)

        repulsion_dist = self.get_parameter('repulsion_distance').value
        repulsion_gain = self.get_parameter('repulsion_gain').value
        attraction_gain = self.get_parameter('attraction_gain').value

        # Attraction
        desired_angular = self.desired_twist.twist.angular.z
        desired_heading = desired_angular * attraction_gain
        fx_attr = math.cos(desired_heading) * attraction_gain
        fy_attr = math.sin(desired_heading) * attraction_gain

        # Repulsion
        fx_rep = fy_rep = 0.0
        min_dist = float('inf')

        for r, ang in zip(ranges, angles):
            if r < repulsion_dist:
                min_dist = min(min_dist, r)
                strength = repulsion_gain * (1.0 / r - 1.0 / repulsion_dist) / (r ** 2)
                if not math.isfinite(strength):
                    strength = repulsion_gain * 10.0
                fx_rep += -strength * math.cos(ang)
                fy_rep += -strength * math.sin(ang)

        fx = fx_attr + fx_rep
        fy = fy_attr + fy_rep

        speed_factor = max(self.get_parameter('min_speed_factor').value,
                           min_dist / repulsion_dist if min_dist < repulsion_dist else 1.0)

        cmd_vel_msg = TwistStamped()
        cmd_vel_msg.header.stamp = self.get_clock().now().to_msg()
        cmd_vel_msg.header.frame_id = "base_link"

        if min_dist < self.get_parameter('safety_margin').value:
            cmd_vel_msg.twist.linear.x = 0.0
            cmd_vel_msg.twist.angular.z = self.get_parameter('max_angular_speed').value * 0.7
            self.get_logger().warn(f"EMERGENCY — obstacle at {min_dist:.3f}m!")
        else:
            cmd_vel_msg.twist.linear.x = self.get_parameter('max_linear_speed').value * speed_factor
            target_angle = math.atan2(fy, fx)
            cmd_vel_msg.twist.angular.z = np.clip(3.0 * target_angle,
                                                  -self.get_parameter('max_angular_speed').value,
                                                  self.get_parameter('max_angular_speed').value)

        self.cmd_pub.publish(cmd_vel_msg)

def main(args=None):
    rclpy.init(args=args)
    node = APFController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()