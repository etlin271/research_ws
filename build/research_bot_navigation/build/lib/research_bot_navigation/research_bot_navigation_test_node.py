#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

class ResearchBotNavigationTestNode(Node):
    def __init__(self):
        super().__init__('research_bot_navigation_test')
        
        # QoS profile for AMCL (/amcl_pose) - TRANSIENT_LOCAL
        amcl_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        
        # QoS profile for RViz2 (/goal_pose) - VOLATILE
        goal_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        
        # Create subscribers with specific QoS profiles
        self.amcl_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.amcl_callback,
            amcl_qos)
        self.get_logger().info('Subscribed to /amcl_pose with TRANSIENT_LOCAL QoS')
        
        self.goal_sub = self.create_subscription(
            PoseStamped,
            '/goal_pose',
            self.goal_callback,
            goal_qos)
        self.get_logger().info('Subscribed to /goal_pose with VOLATILE QoS')
        
        # Store current position and goal
        self.current_pose = None
        self.latest_goal = None
        
        self.get_logger().info('Research Bot Navigation Node has started')

    def amcl_callback(self, msg):
        """Callback for AMCL pose updates"""
        self.current_pose = msg.pose.pose
        self.get_logger().info(f'Current position: x={self.current_pose.position.x:.2f}, '
                              f'y={self.current_pose.position.y:.2f}, '
                              f'z={self.current_pose.position.z:.2f}')

    def goal_callback(self, msg):
        """Callback for goal pose from RViz"""
        if self.current_pose is None:
            self.get_logger().warn('No AMCL pose received yet, cannot process goal')
            return

        # Save the goal pose
        self.latest_goal = msg.pose

        # Log the goal information
        self.get_logger().info(f'Received and saved new goal: '
                              f'x={self.latest_goal.position.x:.2f}, '
                              f'y={self.latest_goal.position.y:.2f}, '
                              f'z={self.latest_goal.position.z:.2f}, '
                              f'orientation: w={self.latest_goal.orientation.w:.2f}, '
                              f'x={self.latest_goal.orientation.x:.2f}, '
                              f'y={self.latest_goal.orientation.y:.2f}, '
                              f'z={self.latest_goal.orientation.z:.2f}')

def main(args=None):
    rclpy.init(args=args)
    
    node = ResearchBotNavigationTestNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()