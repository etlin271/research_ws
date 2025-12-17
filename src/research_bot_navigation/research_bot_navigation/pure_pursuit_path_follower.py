#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, Point
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
import math

class PurePursuitFollowerNode(Node):
    def __init__(self):
        super().__init__('pure_pursuit_follower')

        self.declare_parameter('path_topic', '/planned_path')
        path_topic = self.get_parameter('path_topic').get_parameter_value().string_value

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
        self.amcl_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, amcl_qos)
        self.path_sub = self.create_subscription(Path, path_topic, self.path_callback, path_qos)

        # Publishers
        # We now publish DESIRED velocity (not final cmd_vel)
        self.desired_vel_pub = self.create_publisher(Twist, '/desired_vel', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)  # Keep for debugging if needed

        # Look-ahead point visualization
        self.lookahead_marker_pub = self.create_publisher(Marker, '/lookahead_point', 10)

        self.current_pose = None
        self.path = []
        self.lookahead_distance = 0.5 # 0.25 for real   # meters
        self.linear_speed = 0.4          # m/s
        self.max_angular_speed = 1.0     # rad/s

        self.timer = self.create_timer(0.1, self.pure_pursuit_callback)
        self.get_logger().info(f'Pure Pursuit Follower started → publishing to /desired_vel')

    def amcl_callback(self, msg):
        self.current_pose = msg.pose.pose

    def path_callback(self, msg):
        if len(msg.poses) == 0:
            return
        self.path = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]
        self.get_logger().info(f'Received new path with {len(self.path)} waypoints')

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
        marker.scale.x = marker.scale.y = marker.scale.z = 0.1
        marker.color.g = 1.0
        marker.color.a = 1.0
        marker.lifetime = rclpy.duration.Duration(seconds=0.2).to_msg()
        self.lookahead_marker_pub.publish(marker)

    def pure_pursuit_callback(self):
        if not self.path or self.current_pose is None:
            return

        curr_x = self.current_pose.position.x
        curr_y = self.current_pose.position.y

        # Find closest point on path
        closest_dist = float('inf')
        closest_idx = 0
        for i, (x, y) in enumerate(self.path):
            dist = math.hypot(curr_x - x, curr_y - y)
            if dist < closest_dist:
                closest_dist = dist
                closest_idx = i

        # Find lookahead point
        lookahead_point = None
        for i in range(closest_idx, len(self.path)):
            x, y = self.path[i]
            dist = math.hypot(curr_x - x, curr_y - y)
            if dist >= self.lookahead_distance:
                lookahead_point = (x, y)
                break

        if lookahead_point is None:
            lookahead_point = self.path[-1]

        self.publish_lookahead_marker(lookahead_point)

        # Compute steering
        delta_x = lookahead_point[0] - curr_x
        delta_y = lookahead_point[1] - curr_y
        target_angle = math.atan2(delta_y, delta_x)

        # Current yaw
        qw = self.current_pose.orientation.w
        qz = self.current_pose.orientation.z
        current_yaw = 2 * math.atan2(qz, qw)

        angle_error = math.atan2(math.sin(target_angle - current_yaw),
                                math.cos(target_angle - current_yaw))

        # Create desired twist
        desired_twist = Twist()
        desired_twist.linear.x = self.linear_speed
        desired_twist.angular.z = max(-self.max_angular_speed,
                                     min(self.max_angular_speed, angle_error * 4.0))

        # Check if goal reached
        goal_dist = math.hypot(curr_x - self.path[-1][0], curr_y - self.path[-1][1])
        if goal_dist < 0.3:
            desired_twist.linear.x = 0.0
            desired_twist.angular.z = 0.0
            self.path = []  # Clear path
            self.get_logger().info('Goal reached! Stopping.')

        # Publish desired velocity (for local avoidance to use)
        self.desired_vel_pub.publish(desired_twist)

        # Optional: publish directly for debugging (comment out in production)
        # self.cmd_vel_pub.publish(desired_twist)

def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitFollowerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()