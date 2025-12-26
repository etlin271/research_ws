#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped  # Changed from Twist
from std_msgs.msg import Header
import sys
import select
import tty
import termios

class TeleopSimpleNode(Node):
    def __init__(self):
        super().__init__('teleop_simple_node')

        # Declare parameter for the cmd_vel topic with default '/cmd_vel'
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        cmd_vel_topic = self.get_parameter('cmd_vel_topic').get_parameter_value().string_value

        # Create publisher with TwistStamped instead of Twist
        self.publisher_ = self.create_publisher(TwistStamped, cmd_vel_topic, 10)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.twist_stamped = TwistStamped()
        self.speed_linear = 0.15  # 0.25 m/s
        self.speed_angular = 0.5  # 1.0 rad/s (increased from 0.5 for better responsiveness)
        self.key_pressed = set()
        self.should_exit = False

        # Key bindings: (linear_x, angular_z)
        self.bindings = {
            'w': (1.0, 0.0),   # Forward at 0.5 m/s
            's': (-1.0, 0.0),  # Backward at 0.5 m/s
            'a': (0.0, 1.0),   # Turn left at 1.0 rad/s
            'd': (0.0, -1.0),  # Turn right at 1.0 rad/s
            'x': (0.0, 0.0),   # Stop
        }

        # Set terminal to raw mode
        self.old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())

        self.get_logger().info(f'Simple Teleop: Publishing to {cmd_vel_topic}. Use W to move forward, S to move backward, A to turn left, D to turn right, X to stop. ESC to quit.')

    def read_key(self):
        if sys.stdin in select.select([sys.stdin], [], [], 0)[0]:
            key = sys.stdin.read(1)
            if key == '\x1b':  # ESC key (ASCII 27)
                self.should_exit = True
            return key.lower()
        return None

    def timer_callback(self):
        if self.should_exit:
            self.get_logger().info('Stopping timer and shutting down node...')
            self.timer.cancel()
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
            rclpy.shutdown()
            return

        key = self.read_key()
        if key:
            if key in self.bindings:
                self.key_pressed = {key}  # Update with the latest key
            else:
                self.key_pressed = set()

        linear = 0.0
        angular = 0.0
        for key in self.key_pressed:
            if key == 'x':
                linear = 0.0
                angular = 0.0
                break
            if key in self.bindings:
                linear += self.bindings[key][0]
                angular += self.bindings[key][1]

        if abs(linear) > 1.0:
            linear = 1.0 if linear > 0 else -1.0
        if abs(angular) > 1.0:
            angular = 1.0 if angular > 0 else -1.0

        # Populate TwistStamped message
        self.twist_stamped.header = Header()
        self.twist_stamped.header.stamp = self.get_clock().now().to_msg()
        self.twist_stamped.header.frame_id = 'base_footprint'  # Matches your base_frame_id
        self.twist_stamped.twist.linear.x = linear * self.speed_linear
        self.twist_stamped.twist.angular.z = angular * self.speed_angular
        self.publisher_.publish(self.twist_stamped)
        self.get_logger().info(f'Published: linear.x={self.twist_stamped.twist.linear.x:.2f}, angular.z={self.twist_stamped.twist.angular.z:.2f}')

    def destroy_node(self):
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = TeleopSimpleNode()
    try:
        while rclpy.ok() and not node.should_exit:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()