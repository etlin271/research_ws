#!/usr/bin/env python3

import math
import numpy as np

import rclpy
from rclpy.node import Node

from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


class VFHController(Node):
    def __init__(self):
        super().__init__("vfh_controller")

        # ===============================
        # Topics (hard-coded)
        # ===============================
        self.SCAN_TOPIC = "/scan"
        self.DESIRED_VEL_TOPIC = "/desired_vel"
        self.CMD_VEL_TOPIC = "/cmd_vel"

        # ===============================
        # Robot / Safety parameters
        # ===============================
        self.ROBOT_RADIUS = 0.25       # meters
        self.SAFETY_DISTANCE = 0.15    # meters

        # ===============================
        # Motion limits
        # ===============================
        self.MAX_SPEED = 0.5           # m/s
        self.MAX_YAWRATE = 1.2         # rad/s

        # ===============================
        # VFH tuning
        # ===============================
        self.ANGLE_WEIGHT = 2.0        # Bias toward desired heading
        self.MIN_CLEARANCE = self.ROBOT_RADIUS + self.SAFETY_DISTANCE

        # ===============================
        # State
        # ===============================
        self.scan = None
        self.desired_vel = Twist()

        # ===============================
        # ROS interfaces
        # ===============================
        self.create_subscription(
            LaserScan, self.SCAN_TOPIC, self.cb_scan, 10
        )
        self.create_subscription(
            Twist, self.DESIRED_VEL_TOPIC, self.cb_desired_vel, 10
        )

        self.cmd_pub = self.create_publisher(
            Twist, self.CMD_VEL_TOPIC, 10
        )

        self.create_timer(0.1, self.update)

        self.get_logger().info("VFH controller started")

    # ---------------------------------------
    # Callbacks
    # ---------------------------------------
    def cb_scan(self, msg):
        self.scan = msg

    def cb_desired_vel(self, msg):
        self.desired_vel = msg

    # ---------------------------------------
    # Main update loop
    # ---------------------------------------
    def update(self):
        if self.scan is None:
            return

        desired_speed = self.desired_vel.linear.x
        desired_turn = self.desired_vel.angular.z

        free_angles = self.get_free_angles()

        cmd = Twist()

        if not free_angles:
            # No safe direction → stop
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)
            return

        best_angle = self.select_best_angle(free_angles, desired_turn)

        # Forward speed is reduced if turning sharply
        turn_scale = max(0.2, 1.0 - abs(best_angle))
        cmd.linear.x = min(desired_speed, self.MAX_SPEED) * turn_scale
        cmd.angular.z = max(-self.MAX_YAWRATE,
                            min(self.MAX_YAWRATE, best_angle))

        self.cmd_pub.publish(cmd)

    # ---------------------------------------
    # VFH core
    # ---------------------------------------
    def get_free_angles(self):
        free_angles = []

        ranges = np.array(self.scan.ranges)
        angle = self.scan.angle_min

        for r in ranges:
            if math.isinf(r) or r > self.MIN_CLEARANCE:
                free_angles.append(angle)
            angle += self.scan.angle_increment

        return free_angles

    def select_best_angle(self, free_angles, desired_turn):
        best_angle = 0.0
        best_cost = float("inf")

        for angle in free_angles:
            cost = abs(angle - desired_turn) * self.ANGLE_WEIGHT
            if cost < best_cost:
                best_cost = cost
                best_angle = angle

        return best_angle


def main(args=None):
    rclpy.init(args=args)
    node = VFHController()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == "__main__":
    main()
