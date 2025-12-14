#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Path, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy
import numpy as np
import math
from typing import List, Tuple


class DWALocalPlannerWaypoint(Node):
    def __init__(self):
        super().__init__('dwa_waypoint_follower')

        # ==================== PARAMETERS ====================
        self.declare_parameter('robot_radius', 0.25)
        self.declare_parameter('max_linear_vel', 0.30)
        self.declare_parameter('max_angular_vel', 1.6)
        self.declare_parameter('linear_acc', 0.4)
        self.declare_parameter('angular_acc', 1.5)
        self.declare_parameter('vel_resolution', 0.03)
        self.declare_parameter('ang_resolution', 0.06)
        self.declare_parameter('predict_time', 1.2) # originally 1.8

        # Waypoint control
        self.declare_parameter('waypoint_spacing', 0.30) # originally 0.30
        self.declare_parameter('waypoint_tolerance', 0.35)
        self.declare_parameter('final_goal_tolerance', 0.30)
        self.declare_parameter('stuck_skip_distance', 1.2)

        # Cost weights
        self.declare_parameter('obstacle_weight', 10.0)  # originally 8.0
        self.declare_parameter('velocity_weight', 0.6)
        self.declare_parameter('heading_weight', 12.0)   # TURNING DOMINATES; 10 default

        # Load parameters
        self.robot_radius = self.get_parameter('robot_radius').value
        self.max_v = self.get_parameter('max_linear_vel').value
        self.max_w = self.get_parameter('max_angular_vel').value
        self.v_acc = self.get_parameter('linear_acc').value
        self.w_acc = self.get_parameter('angular_acc').value
        self.v_res = self.get_parameter('vel_resolution').value
        self.w_res = self.get_parameter('ang_resolution').value
        self.predict_time = self.get_parameter('predict_time').value

        self.wp_spacing = self.get_parameter('waypoint_spacing').value
        self.wp_tol = self.get_parameter('waypoint_tolerance').value
        self.final_tol = self.get_parameter('final_goal_tolerance').value
        self.stuck_skip = self.get_parameter('stuck_skip_distance').value

        self.w_obs = self.get_parameter('obstacle_weight').value
        self.w_vel = self.get_parameter('velocity_weight').value
        self.w_heading = self.get_parameter('heading_weight').value

        # State
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self.waypoints: List[Tuple[float, float]] = []
        self.current_wp_idx = 0

        # Sensors
        self.scan_data = None
        self.scan_angles = None

        # Command smoothing
        self.last_v_cmd = 0.0
        self.last_w_cmd = 0.0

        # QoS
        qos = QoSProfile(reliability=QoSReliabilityPolicy.BEST_EFFORT,
                         history=QoSHistoryPolicy.KEEP_LAST, depth=10)

        # Subscriptions
        self.create_subscription(Odometry, '/odom', self.odom_callback, qos)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos)
        self.create_subscription(Path, '/planned_path', self.path_callback, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("DWA Waypoint Follower — FINAL CLEAN VERSION (No Markers) → READY")

    def odom_callback(self, msg: Odometry):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x = p.x
        self.y = p.y
        self.yaw = math.atan2(2.0*(q.w*q.z + q.x*q.y), 1.0 - 2.0*(q.y*q.y + q.z*q.z))
        self.v = msg.twist.twist.linear.x
        self.w = msg.twist.twist.angular.z

    def scan_callback(self, msg: LaserScan):
        ranges = np.array(msg.ranges, dtype=np.float32)
        valid = np.isfinite(ranges)
        ranges[~valid] = 5.0
        self.scan_data = np.clip(ranges, 0.0, 5.0)
        self.scan_angles = msg.angle_min + np.arange(len(ranges)) * msg.angle_increment

    def path_callback(self, msg: Path):
        if len(msg.poses) < 2:
            return

        raw_points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

        # Downsample to ~0.4m spacing
        self.waypoints = [raw_points[0]]
        for point in raw_points[1:]:
            dx = point[0] - self.waypoints[-1][0]
            dy = point[1] - self.waypoints[-1][1]
            if math.hypot(dx, dy) >= self.wp_spacing:
                self.waypoints.append(point)
        if self.waypoints[-1] != raw_points[-1]:
            self.waypoints.append(raw_points[-1])

        self.current_wp_idx = 0
        self.get_logger().info(f"New path → {len(self.waypoints)} waypoints (≈{self.wp_spacing:.2f}m spacing)")

    def get_current_waypoint(self):
        if not self.waypoints or self.current_wp_idx >= len(self.waypoints):
            return None
        return self.waypoints[self.current_wp_idx]

    def advance_waypoint(self):
        if self.current_wp_idx < len(self.waypoints) - 1:
            self.current_wp_idx += 1
            wx, wy = self.waypoints[self.current_wp_idx]
            self.get_logger().info(f"Waypoint {self.current_wp_idx}/{len(self.waypoints)-1} reached → next: ({wx:.2f}, {wy:.2f})")
        else:
            self.get_logger().info("FINAL GOAL REACHED! Stopping.")
            self.waypoints = []
            self.current_wp_idx = 0

    def control_loop(self):
        if not self.waypoints or self.scan_data is None:
            self.cmd_pub.publish(Twist())
            return

        wp = self.get_current_waypoint()
        if wp is None:
            return

        wx, wy = wp
        dist_to_wp = math.hypot(wx - self.x, wy - self.y)

        # Reached waypoint?
        is_final = (self.current_wp_idx == len(self.waypoints) - 1)
        if dist_to_wp < (self.final_tol if is_final else self.wp_tol):
            self.advance_waypoint()
            return

        # Stuck recovery
        if dist_to_wp > self.stuck_skip and self.current_wp_idx < len(self.waypoints) - 3:
            self.get_logger().warn(f"Stuck! Skipping 2 waypoints (dist={dist_to_wp:.2f}m)")
            self.current_wp_idx += 2
            return

        # DWA sampling
        v_min = max(-0.2, self.v - self.v_acc * self.predict_time)
        v_max = min(self.max_v, self.v + self.v_acc * self.predict_time)
        w_min = max(-self.max_w, self.w - self.w_acc * self.predict_time)
        w_max = min(self.max_w, self.w + self.w_acc * self.predict_time)

        best_score = -float('inf')
        best_v = best_w = 0.0

        # Desired heading to current waypoint
        goal_angle = math.atan2(wy - self.y, wx - self.x)
        heading_error = abs((goal_angle - self.yaw + math.pi) % (2*math.pi) - math.pi)

        for v in np.arange(v_min, v_max + self.v_res, self.v_res):
            v = round(v, 3)
            for w in np.arange(w_min, w_max + self.w_res, self.w_res):
                w = round(w, 3)

                if abs(v) < 0.02 and abs(w) < 0.05:
                    continue

                traj = self.predict_trajectory(v, w)
                obs_cost, heading_err_traj, _ = self.trajectory_cost(traj, v, w)

                if obs_cost > 12.0:
                    continue

                # HEADING IS KING
                heading_cost = self.w_heading * heading_err_traj

                # Speed only when aligned
                if heading_err_traj < 0.4:
                    vel_cost = v / self.max_v
                elif heading_err_traj < 0.9:
                    vel_cost = (v / self.max_v) * 0.3
                else:
                    vel_cost = 0.0

                # Bonus for turning when needed
                turning_bonus = 1.2 * abs(w) if heading_error > 0.8 else 0.0

                score = (1.0 / (dist_to_wp + 0.3) +
                         self.w_vel * vel_cost +
                         turning_bonus -
                         self.w_obs * obs_cost -
                         heading_cost)

                if score > best_score:
                    best_score = score
                    best_v = v
                    best_w = w

        # Smooth commands
        best_v = 0.4 * best_v + 0.6 * self.last_v_cmd
        best_w = 0.6 * best_w + 0.4 * self.last_w_cmd
        self.last_v_cmd = best_v
        self.last_w_cmd = best_w

        best_v = np.clip(best_v, -0.5, self.max_v)
        best_w = np.clip(best_w, -self.max_w, self.max_w)

        cmd = Twist()
        cmd.linear.x = float(best_v)
        cmd.angular.z = float(best_w)
        self.cmd_pub.publish(cmd)

        self.get_logger().info(f"WP {self.current_wp_idx} → {dist_to_wp:.2f}m | "
                               f"v:{best_v:+.2f} ω:{best_w:+.2f} | err:{heading_error:.2f}rad")

    def predict_trajectory(self, cmd_v: float, cmd_w: float, dt: float = 0.05):
        traj = []
        x, y, theta = self.x, self.y, self.yaw
        v, w = self.v, self.w
        steps = int(self.predict_time / dt)
        for _ in range(steps):
            if abs(w) < 1e-4:
                x += v * math.cos(theta) * dt
                y += v * math.sin(theta) * dt
            else:
                r = v / w if abs(w) > 1e-4 else 1e9
                dtheta = w * dt
                x += r * (math.sin(theta + dtheta) - math.sin(theta))
                y -= r * (math.cos(theta + dtheta) - math.cos(theta))
                theta += dtheta
            traj.append((x, y))
            v = np.clip(v + np.sign(cmd_v - v) * self.v_acc * dt, min(v, cmd_v), max(v, cmd_v))
            w = np.clip(w + np.sign(cmd_w - w) * self.w_acc * dt, min(w, cmd_w), max(w, cmd_w))
        return traj

    def trajectory_cost(self, traj, cmd_v, cmd_w):
        if self.scan_data is None:
            return float('inf'), 0.0, 0.0

        min_clearance = float('inf')
        final_heading_err = 0.0

        for i, (px, py) in enumerate(traj):
            dx = px - self.x
            dy = py - self.y
            angle = math.atan2(dy, dx) - self.yaw
            angle = (angle + math.pi) % (2*math.pi) - math.pi

            diff = np.abs(self.scan_angles - angle)
            diff = np.minimum(diff, 2*math.pi - diff)
            idx = int(np.argmin(diff))
            clearance = self.scan_data[idx] - self.robot_radius
            if clearance < 0: clearance = 0.0
            min_clearance = min(min_clearance, clearance)

            if i == len(traj) - 1:
                final_heading_err = abs(angle)

        obs_cost = 0.0 if min_clearance > 1.0 else 1.0 / (min_clearance + 0.05)
        return obs_cost, final_heading_err, cmd_v


def main(args=None):
    rclpy.init(args=args)
    node = DWALocalPlannerWaypoint()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()