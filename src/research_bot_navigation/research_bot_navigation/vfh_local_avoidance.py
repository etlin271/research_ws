#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
# Optional visualization (uncomment if you want to see histogram in RViz)
# from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
import math

class VFHLocalAvoidance(Node):
    def __init__(self):
        super().__init__('vfh_local_avoidance')

        # === TUNED PARAMETERS ===
        self.declare_parameter('max_linear_speed', 0.4)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('num_sectors', 100)          # ~3.6° resolution
        self.declare_parameter('max_range', 3.5)            # ← Increased for early detection
        self.declare_parameter('obstacle_threshold', 5.0)   # ← Lowered to block earlier
        self.declare_parameter('sector_width', 8)           # ← Wider valleys for gaps
        self.declare_parameter('target_weight', 4.0)        # ← Reduced to allow deviation
        self.declare_parameter('min_speed_factor', 0.15)

        # Subscriptions
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.desired_vel_sub = self.create_subscription(Twist, '/desired_vel', self.desired_vel_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        # Optional: Visualization publisher
        # self.viz_pub = self.create_publisher(MarkerArray, '/vfh_histogram', 10)

        # State
        self.scan = None
        self.desired_twist = Twist()

        # Send zero velocity on startup
        zero_twist = Twist()
        self.cmd_pub.publish(zero_twist)

        self.timer = self.create_timer(0.05, self.control_loop)  # 20 Hz

        self.get_logger().info('VFH Local Avoidance Node started with improved tuning')

    def desired_vel_callback(self, msg):
        self.desired_twist = msg

    def scan_callback(self, msg):
        self.scan = msg

    def control_loop(self):
        if self.scan is None:
            return

        # Stop if Pure Pursuit isn't commanding motion
        if abs(self.desired_twist.linear.x) < 0.05 and abs(self.desired_twist.angular.z) < 0.1:
            stop_twist = Twist()
            self.cmd_pub.publish(stop_twist)
            return

        ranges = np.array(self.scan.ranges)
        angles = np.linspace(self.scan.angle_min, self.scan.angle_max, len(ranges))
        max_range = self.get_parameter('max_range').value
        ranges = np.nan_to_num(ranges, nan=max_range, posinf=max_range)

        num_sectors = self.get_parameter('num_sectors').value
        sector_angle = 2 * math.pi / num_sectors
        histogram = np.zeros(num_sectors)

        # Build histogram with stronger emphasis on close obstacles
        for r, ang in zip(ranges, angles):
            if r >= max_range:
                continue
            magnitude = (max_range - r) ** 3  # ← Cubed for stronger close response
            sector_idx = int((ang + math.pi) / sector_angle) % num_sectors
            histogram[sector_idx] += magnitude

        # Wider and weighted sector blocking for robot width
        threshold = self.get_parameter('obstacle_threshold').value
        widened = histogram.copy()
        for i in range(num_sectors):
            if histogram[i] > threshold:
                for offset, weight in [(-2, 0.3), (-1, 0.6), (1, 0.6), (2, 0.3)]:
                    widened[(i + offset) % num_sectors] += histogram[i] * weight

        # Target direction from Pure Pursuit angular command
        predicted_dir = self.desired_twist.angular.z * 0.8
        target_dir = predicted_dir

        # Find best direction
        sector_width = self.get_parameter('sector_width').value
        target_weight = self.get_parameter('target_weight').value
        best_cost = float('inf')
        best_dir = 0.0

        for i in range(num_sectors):
            sector_cost = np.mean([widened[(i + j) % num_sectors] for j in range(-sector_width, sector_width + 1)])
            dir_rad = (i * sector_angle) - math.pi
            dir_diff = abs(math.atan2(math.sin(dir_rad - target_dir), math.cos(dir_rad - target_dir)))
            cost = sector_cost + target_weight * dir_diff

            # Only consider clearly free sectors
            if cost < best_cost and sector_cost < threshold * 0.7:
                best_cost = cost
                best_dir = dir_rad

        # Output command
        twist = Twist()

        if best_cost >= float('inf') or best_cost > threshold * 10:
            twist.linear.x = 0.0
            twist.angular.z = 0.7 * self.get_parameter('max_angular_speed').value
            self.get_logger().warn('VFH: Heavily blocked — stopping and spinning')
        else:
            speed_factor = max(self.get_parameter('min_speed_factor').value,
                               1.0 - (best_cost / (threshold * 15)))
            twist.linear.x = self.get_parameter('max_linear_speed').value * speed_factor
            steer_gain = 3.0
            twist.angular.z = np.clip(steer_gain * math.atan2(math.sin(best_dir), math.cos(best_dir)),
                                      -self.get_parameter('max_angular_speed').value,
                                      self.get_parameter('max_angular_speed').value)

        self.cmd_pub.publish(twist)

        # === OPTIONAL VISUALIZATION (uncomment to enable) ===
        # marker_array = MarkerArray()
        # for i in range(num_sectors):
        #     marker = Marker()
        #     marker.header.frame_id = "base_link"
        #     marker.type = Marker.CYLINDER
        #     marker.action = Marker.ADD
        #     marker.id = i
        #     angle = (i * sector_angle) - math.pi
        #     dist = widened[i] / 30.0
        #     marker.pose.position.x = dist * math.cos(angle)
        #     marker.pose.position.y = dist * math.sin(angle)
        #     marker.scale.x = marker.scale.y = 0.05
        #     marker.scale.z = max(0.01, widened[i] / 15.0)
        #     marker.color.a = 1.0
        #     if widened[i] > threshold:
        #         marker.color.r = 1.0
        #     else:
        #         marker.color.g = 1.0
        #     marker_array.markers.append(marker)
        #
        # # Best direction arrow
        # arrow = Marker()
        # arrow.header.frame_id = "base_link"
        # arrow.type = Marker.ARROW
        # arrow.id = num_sectors
        # arrow.scale.x = 0.8; arrow.scale.y = 0.15; arrow.scale.z = 0.1
        # arrow.pose.position.x = 0.8 * math.cos(best_dir)
        # arrow.pose.position.y = 0.8 * math.sin(best_dir)
        # arrow.color.g = 1.0; arrow.color.b = 1.0; arrow.color.a = 1.0
        # marker_array.markers.append(arrow)
        #
        # self.viz_pub.publish(marker_array)

def main(args=None):
    rclpy.init(args=args)
    node = VFHLocalAvoidance()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()