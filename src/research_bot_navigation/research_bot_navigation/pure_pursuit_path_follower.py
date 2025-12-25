#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped, Point
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
import math

class PurePursuitFollowerNode(Node):
    def __init__(self):
        super().__init__('pure_pursuit_follower')
        
        # Declare parameter for path topic
        self.declare_parameter('path_topic', 'planned_path')
        path_topic = self.get_parameter('path_topic').get_parameter_value().string_value
        
        # Declare parameter for cmd_vel topic (default is '/cmd_vel')
        self.declare_parameter('cmd_vel_topic', '/desired_vel')
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value
        
        # QoS profiles
        amcl_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        path_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        
        # Subscriptions
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, amcl_qos
        )
        self.path_sub = self.create_subscription(
            Path, path_topic, self.path_callback, path_qos
        )
        
        # Publisher for cmd_vel using TwistStamped and the remappable topic
        self.cmd_vel_pub = self.create_publisher(TwistStamped, cmd_vel_topic, 10)
        
        # Publisher for look-ahead point marker
        self.lookahead_marker_pub = self.create_publisher(Marker, '/lookahead_point', 10)
        
        # Initialize variables
        self.current_pose = None
        self.path = []
        self.lookahead_distance = 0.5
        self.linear_speed = 0.25
        self.max_angular_speed = 1.0
        
        self.timer = self.create_timer(0.1, self.pure_pursuit_callback)
        self.get_logger().info(f'Pure Pursuit Follower Node started, following {path_topic}, publishing to {cmd_vel_topic}')

    def amcl_callback(self, msg):
        self.current_pose = msg.pose.pose

    def path_callback(self, msg):
        self.path = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]
        self.get_logger().info(f'Re Wceived new path with {len(self.path)} waypoints')

    def publish_lookahead_marker(self, lookahead_point):
        marker = Marker()
        marker.header.frame_id = "map"
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = "lookahead_point"
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = lookahead_point[0]
        marker.pose.position.y = lookahead_point[1]
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.1  # 10cm sphere
        marker.scale.y = 0.1
        marker.scale.z = 0.1
        marker.color.r = 0.0
        marker.color.g = 1.0  # Green
        marker.color.b = 0.0
        marker.color.a = 1.0  # Opaque
        marker.lifetime = rclpy.duration.Duration(seconds=0.2).to_msg()  # 0.2s lifetime
        self.lookahead_marker_pub.publish(marker)
        self.get_logger().debug(f'Look-ahead point: ({lookahead_point[0]:.2f}, {lookahead_point[1]:.2f})')

    def pure_pursuit_callback(self):
        if not self.path or self.current_pose is None:
            return

        curr_x = self.current_pose.position.x
        curr_y = self.current_pose.position.y

        # Find the closest point on the path to the current position
        closest_dist = float('inf')
        closest_idx = 0
        for i in range(len(self.path)):
            x, y = self.path[i]
            dist = math.sqrt((curr_x - x)**2 + (curr_y - y)**2)
            if dist < closest_dist:
                closest_dist = dist
                closest_idx = i

        # Look for a point at least lookahead_distance away, but don't wrap around
        lookahead_point = None
        for i in range(closest_idx, len(self.path)):
            x, y = self.path[i]
            dist = math.sqrt((curr_x - x)**2 + (curr_y - y)**2)
            if dist >= self.lookahead_distance:
                lookahead_point = (x, y)
                break
        
        # If no point is found at or beyond lookahead_distance, use the last point
        if lookahead_point is None:
            lookahead_point = self.path[-1]
            self.get_logger().debug('Look-ahead point set to end of path')

        # Publish look-ahead point marker
        self.publish_lookahead_marker(lookahead_point)

        delta_x = lookahead_point[0] - curr_x
        delta_y = lookahead_point[1] - curr_y
        target_angle = math.atan2(delta_y, delta_x)

        qw = self.current_pose.orientation.w
        qz = self.current_pose.orientation.z
        current_angle = 2 * math.atan2(qz, qw)
        angle_error = math.atan2(math.sin(target_angle - current_angle), math.cos(target_angle - current_angle))

        # Create TwistStamped message
        cmd_vel = TwistStamped()
        cmd_vel.header.stamp = self.get_clock().now().to_msg()
        cmd_vel.header.frame_id = "base_link"  # Assuming the twist is in the robot's base frame
        cmd_vel.twist.linear.x = self.linear_speed
        cmd_vel.twist.angular.z = min(self.max_angular_speed, max(-self.max_angular_speed, angle_error * 2.0))

        goal_dist = math.sqrt((curr_x - self.path[-1][0])**2 + (curr_y - self.path[-1][1])**2)
        if goal_dist < 0.1:
            cmd_vel.twist.linear.x = 0.0
            cmd_vel.twist.angular.z = 0.0
            self.path = []
            self.get_logger().info('Goal reached!')

        self.cmd_vel_pub.publish(cmd_vel)

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitFollowerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()