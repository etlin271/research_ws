#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import serial
import time

class CmdVelToTeensy(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_teensy')
        # Open serial connection to Teensy
        self.serial_port = serial.Serial(
            port='/dev/ttyACM0',  # Adjust this based on your Teensy port
            baudrate=115200,      # Match Teensy baud rate
            timeout=1
        )
        time.sleep(2)  # Wait for serial connection to stabilize

        # Subscribe to cmd_vel topic
        self.subscription = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            10
        )
        self.get_logger().info("Node started, listening to cmd_vel...")

    def cmd_vel_callback(self, msg):
        # Extract linear and angular velocities
        linear_vel = msg.linear.x
        angular_vel = msg.angular.z

        # Format as "linear_vel,angular_vel\n"
        command = f"{linear_vel:.3f},{angular_vel:.3f}\n"
        
        try:
            # Send to Teensy
            self.serial_port.write(command.encode('utf-8'))
            self.get_logger().info(f"Sent to Teensy: {command.strip()}")
        except serial.SerialException as e:
            self.get_logger().error(f"Serial error: {e}")

    def __del__(self):
        # Close serial port on shutdown
        if self.serial_port.is_open:
            self.serial_port.close()

def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToTeensy()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()