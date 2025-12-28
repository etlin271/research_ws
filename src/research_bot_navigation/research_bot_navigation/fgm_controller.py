#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
import math

class FGMController(Node):
    def __init__(self):
        super().__init__('fgm_controller')

        # Parameters
        self.declare_parameter('max_linear_speed', 0.2)
        self.declare_parameter('max_angular_speed', 0.8)
        self.declare_parameter('gap_min_dist', 0.3)
        self.declare_parameter('alpha', 5.0)
        self.declare_parameter('cmd_vel_topic', '/diff_cont/cmd_vel')

        cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value

        # Subscriptions
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.desired_vel_sub = self.create_subscription(TwistStamped, '/desired_vel', self.desired_vel_callback, 10)

        # Publishers
        self.cmd_pub = self.create_publisher(TwistStamped, cmd_vel_topic, 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/fgm_gaps', 10)

        # State
        self.scan = None
        self.desired_twist = TwistStamped()
        self.marker_id = 0

        self.timer = self.create_timer(0.05, self.control_loop)

        self.get_logger().info('FGM Controller STARTED — always active, waiting for /desired_vel and /scan')

    def desired_vel_callback(self, msg):
        self.desired_twist = msg
        self.get_logger().info(f'Received /desired_vel: linear.x={msg.twist.linear.x:.3f}, angular.z={msg.twist.angular.z:.3f}')

    def scan_callback(self, msg):
        self.scan = msg
        # Log every 100 scans to avoid spam
        if self.get_timer_calls() % 100 == 0:
            self.get_logger().info(f'Received /scan — ranges: {len(msg.ranges)} points, angle_increment: {msg.angle_increment:.4f}')

    def get_timer_calls(self):
        # Helper to count timer calls (for throttling logs)
        if not hasattr(self, '_timer_count'):
            self._timer_count = 0
        self._timer_count += 1
        return self._timer_count

    def publish_gap_markers(self, gaps, best_center_angle, scan_header):
        marker_array = MarkerArray()
        self.marker_id += 1

        for gap in gaps:
            if len(gap) < 5:
                continue
            center_idx = (gap[0] + gap[-1]) // 2
            angle = self.scan.angle_min + center_idx * self.scan.angle_increment
            dist = min(self.scan.ranges[center_idx], 3.0)

            marker = Marker()
            marker.header = scan_header
            marker.ns = "gap_centers"
            marker.id = self.marker_id + center_idx
            marker.type = Marker.SPHERE
            marker.action = Marker.ADD
            marker.pose.position.x = dist * math.cos(angle)
            marker.pose.position.y = dist * math.sin(angle)
            marker.pose.position.z = 0.1
            marker.scale.x = marker.scale.y = marker.scale.z = 0.15
            marker.color.g = 1.0
            marker.color.a = 0.7
            marker.lifetime = rclpy.duration.Duration(seconds=0.2).to_msg()
            marker_array.markers.append(marker)

        if gaps:
            arrow = Marker()
            arrow.header = scan_header
            arrow.ns = "selected_gap"
            arrow.id = 999999
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.orientation.w = math.cos(best_center_angle / 2)
            arrow.pose.orientation.z = math.sin(best_center_angle / 2)
            arrow.scale.x = 1.5
            arrow.scale.y = 0.15
            arrow.scale.z = 0.2
            arrow.color.b = 1.0
            arrow.color.a = 1.0
            arrow.lifetime = rclpy.duration.Duration(seconds=0.2).to_msg()
            marker_array.markers.append(arrow)

        self.marker_pub.publish(marker_array)

    def control_loop(self):
        if self.scan is None:
            return

        # Only stop if no goal (no linear or angular command)
        if self.desired_twist.twist.linear.x == 0.0 and abs(self.desired_twist.twist.angular.z) < 0.1:
            stop_cmd = TwistStamped()
            stop_cmd.header.stamp = self.get_clock().now().to_msg()
            stop_cmd.header.frame_id = "base_link"
            self.cmd_pub.publish(stop_cmd)
            return

        ranges = np.array(self.scan.ranges)
        angles = np.linspace(self.scan.angle_min, self.scan.angle_max, len(ranges))

        free_mask = ranges > self.get_parameter('gap_min_dist').value

        gaps = []
        current_gap = []
        for i in range(len(ranges)):
            if free_mask[i]:
                current_gap.append(i)
            else:
                if len(current_gap) > 5:
                    gaps.append(current_gap)
                current_gap = []

        if len(current_gap) > 5:
            gaps.append(current_gap)

        desired_heading = self.desired_twist.twist.angular.z
        best_center_angle = desired_heading

        if gaps:
            best_score = -float('inf')
            for gap in gaps:
                center_idx = (gap[0] + gap[-1]) // 2
                center_angle = angles[center_idx]
                gap_size = len(gap) * abs(angles[1] - angles[0])
                heading_error = abs(math.atan2(math.sin(center_angle - desired_heading),
                                              math.cos(center_angle - desired_heading)))
                score = gap_size - self.get_parameter('alpha').value * heading_error
                if score > best_score:
                    best_score = score
                    best_center_angle = center_angle

        self.publish_gap_markers(gaps, best_center_angle, self.scan.header)

        cmd = TwistStamped()
        cmd.header.stamp = self.get_clock().now().to_msg()
        cmd.header.frame_id = "base_link"

        if not gaps:
            cmd.twist.angular.z = self.get_parameter('max_angular_speed').value * 0.5
            self.get_logger().warn("FGM: No gaps detected — spinning in place")
        else:
            cmd.twist.linear.x = self.get_parameter('max_linear_speed').value * 0.8
            steer_error = math.atan2(math.sin(best_center_angle), math.cos(best_center_angle))
            cmd.twist.angular.z = np.clip(3.0 * steer_error,
                                          -self.get_parameter('max_angular_speed').value,
                                          self.get_parameter('max_angular_speed').value)

        self.cmd_pub.publish(cmd)
        self.get_logger().debug(f'Publishing cmd_vel: linear.x={cmd.twist.linear.x:.3f}, angular.z={cmd.twist.angular.z:.3f}')

def main(args=None):
    rclpy.init(args=args)
    node = FGMController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()