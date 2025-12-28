#!/usr/bin/env python3
import math
from typing import List, Tuple, Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped, Point
from nav_msgs.msg import Path, OccupancyGrid
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker

from tf2_ros import Buffer, TransformListener


def clamp(x: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, x))


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def yaw_from_quat(q) -> float:
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def point_to_segment_distance(px: float, py: float, ax: float, ay: float, bx: float, by: float) -> float:
    abx = bx - ax
    aby = by - ay
    apx = px - ax
    apy = py - ay
    ab2 = abx * abx + aby * aby
    if ab2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = (apx * abx + apy * aby) / ab2
    t = clamp(t, 0.0, 1.0)
    cx = ax + t * abx
    cy = ay + t * aby
    return math.hypot(px - cx, py - cy)


def point_to_polyline_distance(px: float, py: float, poly: List[Tuple[float, float]]) -> float:
    if len(poly) == 0:
        return float("inf")
    if len(poly) == 1:
        return math.hypot(px - poly[0][0], py - poly[0][1])
    best = float("inf")
    for i in range(len(poly) - 1):
        ax, ay = poly[i]
        bx, by = poly[i + 1]
        d = point_to_segment_distance(px, py, ax, ay, bx, by)
        if d < best:
            best = d
    return best


class PurePursuitFTGController(Node):
    def __init__(self):
        super().__init__('pure_pursuit_ftg_controller')

        # -------------------------
        # Parameters
        # -------------------------
        self.declare_parameter("path_topic", "planned_path")
        self.declare_parameter("cmd_vel_topic", "/diff_cont/cmd_vel")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("map_topic", "/map")

        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_footprint")

        # Pure Pursuit
        self.declare_parameter("lookahead_distance", 0.5)
        self.declare_parameter("pp_linear_speed", 0.25) #0.25
        self.declare_parameter("pp_kp_angular", 2.0)
        self.declare_parameter("max_angular_speed", 1.0) #1.2 og AND WORKED

        # Path corridor gating
        self.declare_parameter("path_ahead_length", 1.6)
        self.declare_parameter("corridor_radius", 0.25)
        self.declare_parameter("front_fov_deg", 120.0)

        # Static map classification
        self.declare_parameter("occupied_thresh", 50)
        self.declare_parameter("static_inflate_radius", 0.15)

        # FTG
        self.declare_parameter("bubble_radius", 0.32) #0.22 og 0.30 WORKED
        self.declare_parameter("free_threshold", 1.0)
        self.declare_parameter("front_corridor_half_angle", 0.55)  # in BASE frame
        self.declare_parameter("stop_distance", 0.40)
        self.declare_parameter("ftg_kp_steer", 1.6) #2.2 og 1.8 WORKED
        self.declare_parameter("ftg_max_speed", 0.25) #0.25 og
        self.declare_parameter("ftg_min_speed", 0.05)
        self.declare_parameter("ftg_smooth_window", 7) #5 og
        self.declare_parameter("score_w_clearance", 2.0) #1.0 og
        self.declare_parameter("score_w_align", 1.0) #1.6 og

        # Mode persistence
        self.declare_parameter("activate_persistence_frames", 3) #2 og
        self.declare_parameter("deactivate_clear_frames", 10) #4 og

        # Debug visualization controls
        self.declare_parameter("publish_debug_markers", True)
        self.declare_parameter("debug_publish_rate_hz", 10.0)
        self.declare_parameter("debug_max_unexpected_points", 200)
        self.declare_parameter("debug_gap_arc_radius", 1.0)  # meters in base, then projected into map

        # -------------------------
        # Topics and QoS
        # -------------------------
        self.path_topic = self.get_parameter("path_topic").value
        self.cmd_vel_topic = self.get_parameter("cmd_vel_topic").value
        self.scan_topic = self.get_parameter("scan_topic").value
        self.map_topic = self.get_parameter("map_topic").value

        amcl_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )
        path_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        scan_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
        )
        map_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.amcl_sub = self.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.amcl_callback, amcl_qos)
        self.path_sub = self.create_subscription(Path, self.path_topic, self.path_callback, path_qos)
        self.scan_sub = self.create_subscription(LaserScan, self.scan_topic, self.scan_callback, scan_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, self.map_topic, self.map_callback, map_qos)

        self.cmd_pub = self.create_publisher(TwistStamped, self.cmd_vel_topic, 10)

        # Debug marker publishers
        self.marker_pub = self.create_publisher(Marker, "/pp_ftg_debug_markers", 10)
        self.lookahead_marker_pub = self.create_publisher(Marker, "/lookahead_point", 10)

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # -------------------------
        # State
        # -------------------------
        self.current_pose = None
        self.path: List[Tuple[float, float]] = []
        self.latest_scan: Optional[LaserScan] = None

        self.map: Optional[OccupancyGrid] = None
        self.map_np: Optional[np.ndarray] = None
        self.map_res: float = 0.0
        self.map_origin_x: float = 0.0
        self.map_origin_y: float = 0.0
        self.map_w: int = 0
        self.map_h: int = 0

        self.ftg_active = False
        self._active_count = 0
        self._clear_count = 0
        self._last_log_state = None

        # Latest debug artifacts
        self._last_unexpected_points_map: List[Tuple[float, float]] = []
        self._last_path_ahead_map: List[Tuple[float, float]] = []
        self._last_chosen_gap_angles_base: Optional[Tuple[float, float]] = None  # (a_base, b_base)
        self._last_chosen_angle_base: Optional[float] = None

        # Timers
        self.control_timer = self.create_timer(0.1, self.control_loop)
        dbg_rate = float(self.get_parameter("debug_publish_rate_hz").value)
        if dbg_rate > 0:
            self.debug_timer = self.create_timer(1.0 / dbg_rate, self.publish_debug_markers)

        self.get_logger().info(
            f"Started. path={self.path_topic}, scan={self.scan_topic}, map={self.map_topic}, cmd={self.cmd_vel_topic}"
        )

    # -------------------------
    # Callbacks
    # -------------------------
    def amcl_callback(self, msg: PoseWithCovarianceStamped):
        self.current_pose = msg.pose.pose

    def path_callback(self, msg: Path):
        self.path = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.get_logger().info(f"Received new path with {len(self.path)} waypoints")

    def scan_callback(self, msg: LaserScan):
        self.latest_scan = msg

    def map_callback(self, msg: OccupancyGrid):
        self.map = msg
        self.map_res = float(msg.info.resolution)
        self.map_origin_x = float(msg.info.origin.position.x)
        self.map_origin_y = float(msg.info.origin.position.y)
        self.map_w = int(msg.info.width)
        self.map_h = int(msg.info.height)

        data = np.array(msg.data, dtype=np.int16)
        if data.size == self.map_w * self.map_h:
            self.map_np = data.reshape((self.map_h, self.map_w))
        else:
            self.map_np = None
            self.get_logger().warn("OccupancyGrid data size mismatch; ignoring map array.")

    # -------------------------
    # TF helpers
    # -------------------------
    def get_map_pose(self) -> Optional[Tuple[float, float, float]]:
        map_frame = self.get_parameter("map_frame").value
        base_frame = self.get_parameter("base_frame").value

        try:
            tf = self.tf_buffer.lookup_transform(map_frame, base_frame, rclpy.time.Time(),
                                                 timeout=Duration(seconds=0.05))
            tx = float(tf.transform.translation.x)
            ty = float(tf.transform.translation.y)
            yaw = yaw_from_quat(tf.transform.rotation)
            return tx, ty, yaw
        except Exception:
            pass

        if self.current_pose is None:
            return None
        x = float(self.current_pose.position.x)
        y = float(self.current_pose.position.y)
        yaw = yaw_from_quat(self.current_pose.orientation)
        return x, y, yaw

    def get_base_T_frame(self, child_frame: str) -> Optional[Tuple[float, float, float]]:
        base_frame = self.get_parameter("base_frame").value
        try:
            tf = self.tf_buffer.lookup_transform(base_frame, child_frame, rclpy.time.Time(),
                                                 timeout=Duration(seconds=0.05))
            tx = float(tf.transform.translation.x)
            ty = float(tf.transform.translation.y)
            yaw = yaw_from_quat(tf.transform.rotation)
            return tx, ty, yaw
        except Exception:
            return None

    @staticmethod
    def transform_point_2d(x: float, y: float, tx: float, ty: float, yaw: float) -> Tuple[float, float]:
        c = math.cos(yaw)
        s = math.sin(yaw)
        xp = c * x - s * y + tx
        yp = s * x + c * y + ty
        return xp, yp

    # -------------------------
    # Pure Pursuit
    # -------------------------
    def compute_pure_pursuit(self, pose_xyyaw: Tuple[float, float, float]) -> Tuple[float, float, float, Tuple[float, float]]:
        if not self.path:
            return 0.0, 0.0, 0.0, (0.0, 0.0)

        lookahead_distance = float(self.get_parameter("lookahead_distance").value)
        v = float(self.get_parameter("pp_linear_speed").value)
        kp = float(self.get_parameter("pp_kp_angular").value)
        max_w = float(self.get_parameter("max_angular_speed").value)

        x, y, yaw = pose_xyyaw

        closest_idx = 0
        best = float("inf")
        for i, (px, py) in enumerate(self.path):
            d = math.hypot(px - x, py - y)
            if d < best:
                best = d
                closest_idx = i

        lookahead = None
        for i in range(closest_idx, len(self.path)):
            px, py = self.path[i]
            if math.hypot(px - x, py - y) >= lookahead_distance:
                lookahead = (px, py)
                break
        if lookahead is None:
            lookahead = self.path[-1]

        target_angle_map = math.atan2(lookahead[1] - y, lookahead[0] - x)
        err = wrap_angle(target_angle_map - yaw)
        w = clamp(kp * err, -max_w, max_w)

        goal_dist = math.hypot(self.path[-1][0] - x, self.path[-1][1] - y)
        if goal_dist < 0.10:
            self.get_logger().info("Goal reached!")
            self.path = []
            return 0.0, 0.0, 0.0, lookahead

        return v, w, err, lookahead

    # -------------------------
    # Map classification
    # -------------------------
    def _map_cell(self, mx: int, my: int) -> Optional[int]:
        if self.map_np is None:
            return None
        if mx < 0 or my < 0 or mx >= self.map_w or my >= self.map_h:
            return None
        return int(self.map_np[my, mx])

    def is_static_occupied_near(self, x_map: float, y_map: float) -> bool:
        if self.map_np is None or self.map is None:
            return False

        occ_thresh = int(self.get_parameter("occupied_thresh").value)
        inflate = float(self.get_parameter("static_inflate_radius").value)
        res = self.map_res
        if res <= 0:
            return False

        mx = int((x_map - self.map_origin_x) / res)
        my = int((y_map - self.map_origin_y) / res)

        rad_cells = max(0, int(math.ceil(inflate / res)))

        for dy in range(-rad_cells, rad_cells + 1):
            for dx in range(-rad_cells, rad_cells + 1):
                c = self._map_cell(mx + dx, my + dy)
                if c is None:
                    continue
                if c >= occ_thresh:
                    return True
        return False

    # -------------------------
    # Path ahead polyline in base and map
    # -------------------------
    def extract_path_ahead_map(self, pose_xyyaw: Tuple[float, float, float]) -> List[Tuple[float, float]]:
        if not self.path:
            return []

        x, y, _ = pose_xyyaw
        ahead_len = float(self.get_parameter("path_ahead_length").value)

        closest_idx = 0
        best = float("inf")
        for i, (px, py) in enumerate(self.path):
            d = math.hypot(px - x, py - y)
            if d < best:
                best = d
                closest_idx = i

        out = [self.path[closest_idx]]
        acc = 0.0
        prev = self.path[closest_idx]
        for i in range(closest_idx + 1, len(self.path)):
            p = self.path[i]
            acc += math.hypot(p[0] - prev[0], p[1] - prev[1])
            out.append(p)
            prev = p
            if acc >= ahead_len:
                break
        return out

    def map_to_base(self, pose_xyyaw: Tuple[float, float, float], p_map: Tuple[float, float]) -> Tuple[float, float]:
        rx, ry, yaw = pose_xyyaw
        dx = p_map[0] - rx
        dy = p_map[1] - ry
        c = math.cos(-yaw)
        s = math.sin(-yaw)
        xb = dx * c - dy * s
        yb = dx * s + dy * c
        return xb, yb

    def get_path_ahead_base(self, pose_xyyaw: Tuple[float, float, float]) -> List[Tuple[float, float]]:
        pts_map = self.extract_path_ahead_map(pose_xyyaw)
        self._last_path_ahead_map = pts_map[:]  # for debug
        return [self.map_to_base(pose_xyyaw, p) for p in pts_map]

    # -------------------------
    # FTG
    # -------------------------
    def _smooth_ranges(self, r: np.ndarray, window: int) -> np.ndarray:
        if window <= 1:
            return r
        window = int(window)
        if window % 2 == 0:
            window += 1
        kernel = np.ones(window, dtype=np.float32) / float(window)
        pad = window // 2
        rp = np.pad(r, (pad, pad), mode="edge")
        return np.convolve(rp, kernel, mode="valid")

    def compute_ftg(self, scan: LaserScan, target_angle_pp_base: float, scan_yaw_in_base: float):
        """
        Returns:
          v_ftg, w_ftg, valid,
          chosen_angle_base,
          d_min_front,
          gap_angles_base (a_base, b_base) for visualization
        """
        bubble_radius = float(self.get_parameter("bubble_radius").value)
        free_threshold = float(self.get_parameter("free_threshold").value)
        half_corr_base = float(self.get_parameter("front_corridor_half_angle").value)
        stop_dist = float(self.get_parameter("stop_distance").value)
        kp_steer = float(self.get_parameter("ftg_kp_steer").value)
        max_w = float(self.get_parameter("max_angular_speed").value)
        v_max = float(self.get_parameter("ftg_max_speed").value)
        v_min = float(self.get_parameter("ftg_min_speed").value)
        smooth_win = int(self.get_parameter("ftg_smooth_window").value)
        w_clear = float(self.get_parameter("score_w_clearance").value)
        w_align = float(self.get_parameter("score_w_align").value)

        ranges = np.array(scan.ranges, dtype=np.float32)
        rmin = float(scan.range_min)
        rmax = float(scan.range_max)
        ranges = np.nan_to_num(ranges, nan=rmax, posinf=rmax, neginf=rmin)
        ranges = np.clip(ranges, rmin, rmax)
        ranges = self._smooth_ranges(ranges, smooth_win)

        angles_scan = scan.angle_min + np.arange(len(ranges), dtype=np.float32) * scan.angle_increment
        angles_base = np.vectorize(wrap_angle)(angles_scan + scan_yaw_in_base)

        # Safety front distance (BASE)
        front_mask = (angles_base >= -half_corr_base) & (angles_base <= half_corr_base)
        d_min_front = float(np.min(ranges[front_mask])) if np.any(front_mask) else float(np.min(ranges))
        if d_min_front <= stop_dist:
            return 0.0, 0.0, False, 0.0, d_min_front, None

        # Bubble around closest in +/-90deg (BASE)
        fov_mask = (angles_base >= -math.radians(90.0)) & (angles_base <= math.radians(90.0))
        masked_ranges = np.where(fov_mask, ranges, rmax)
        i_min = int(np.argmin(masked_ranges))
        d_closest = float(masked_ranges[i_min])

        if d_closest < rmax:
            if d_closest <= bubble_radius:
                half_ang = math.pi / 2.0
            else:
                half_ang = math.asin(clamp(bubble_radius / d_closest, 0.0, 1.0))
            k = int(abs(half_ang / scan.angle_increment))
            lo = max(0, i_min - k)
            hi = min(len(ranges) - 1, i_min + k)
            ranges[lo:hi + 1] = 0.0

        free = (ranges > free_threshold) & fov_mask
        if not np.any(free):
            free = (ranges > (stop_dist + 0.05)) & fov_mask
            if not np.any(free):
                return 0.0, 0.0, False, 0.0, d_min_front, None

        free_idx = np.where(free)[0]
        splits = np.where(np.diff(free_idx) > 1)[0]
        segments = []
        start = 0
        for s in splits:
            segments.append((free_idx[start], free_idx[s]))
            start = s + 1
        segments.append((free_idx[start], free_idx[-1]))

        best_seg = None
        best_score = -1e9
        for a, b in segments:
            width = b - a + 1
            mid = (a + b) // 2
            seg_angle_base = float(angles_base[mid])
            align_pen = abs(wrap_angle(seg_angle_base - target_angle_pp_base))
            score = float(width) - 10.0 * align_pen
            if score > best_score:
                best_score = score
                best_seg = (a, b)

        if best_seg is None:
            return 0.0, 0.0, False, 0.0, d_min_front, None

        a, b = best_seg
        idxs = np.arange(a, b + 1, dtype=np.int32)
        seg_ranges = ranges[idxs]
        seg_angles_base = angles_base[idxs]

        clear_norm = np.clip(seg_ranges / max(rmax, 1e-3), 0.0, 1.0)
        ang_diff = np.abs(np.arctan2(np.sin(seg_angles_base - target_angle_pp_base), np.cos(seg_angles_base - target_angle_pp_base)))
        align_norm = 1.0 - np.clip(ang_diff / math.pi, 0.0, 1.0)

        scores = w_clear * clear_norm + w_align * align_norm
        chosen_idx = int(idxs[int(np.argmax(scores))])
        chosen_angle_base = float(angles_base[chosen_idx])

        w_ftg = clamp(kp_steer * chosen_angle_base, -max_w, max_w)

        d_hi = max(1.2, stop_dist + 0.1)
        frac = clamp((d_min_front - stop_dist) / (d_hi - stop_dist), 0.0, 1.0)
        v_base = v_min + frac * (v_max - v_min)
        turn_scale = 1.0 - clamp(abs(w_ftg) / max(max_w, 1e-3), 0.0, 1.0) * 0.7
        v_ftg = clamp(v_base * turn_scale, 0.0, v_max)

        gap_angles_base = (float(angles_base[a]), float(angles_base[b]))
        return v_ftg, w_ftg, True, chosen_angle_base, d_min_front, gap_angles_base

    # -------------------------
    # Activation gate + capture unexpected points for debug
    # -------------------------
    def unexpected_obstacle_near_path(self, pose_xyyaw: Tuple[float, float, float], scan: LaserScan,
                                      base_T_scan: Tuple[float, float, float]) -> Tuple[bool, float]:
        """
        Also stores unexpected points (map frame) for visualization.
        """
        self._last_unexpected_points_map = []

        if self.map_np is None or self.map is None:
            return False, float("inf")

        path_base = self.get_path_ahead_base(pose_xyyaw)
        if len(path_base) < 2:
            return False, float("inf")

        corridor_r = float(self.get_parameter("corridor_radius").value)
        fov_deg = float(self.get_parameter("front_fov_deg").value)
        half_fov = math.radians(max(10.0, min(180.0, fov_deg)) / 2.0)

        ranges = np.array(scan.ranges, dtype=np.float32)
        rmin = float(scan.range_min)
        rmax = float(scan.range_max)
        ranges = np.nan_to_num(ranges, nan=rmax, posinf=rmax, neginf=rmin)
        ranges = np.clip(ranges, rmin, rmax)

        angles_scan = scan.angle_min + np.arange(len(ranges), dtype=np.float32) * scan.angle_increment

        mask = (angles_scan >= -half_fov) & (angles_scan <= half_fov) & (ranges > (rmin + 1e-3)) & (ranges < (rmax - 1e-3))
        idxs = np.where(mask)[0]
        if idxs.size == 0:
            return False, float("inf")

        # downsample
        step = 2 if idxs.size > 600 else 1
        idxs = idxs[::step]

        rx, ry, yaw_map = pose_xyyaw
        c_map = math.cos(yaw_map)
        s_map = math.sin(yaw_map)

        tx, ty, yaw_scan_in_base = base_T_scan

        best_dist = float("inf")
        triggered = False

        max_pts = int(self.get_parameter("debug_max_unexpected_points").value)

        for i in idxs:
            r = float(ranges[i])
            a = float(angles_scan[i])

            # scan point
            xs = r * math.cos(a)
            ys = r * math.sin(a)

            # scan -> base
            xb, yb = self.transform_point_2d(xs, ys, tx, ty, yaw_scan_in_base)
            if xb <= 0.0:
                continue

            # base -> map
            x_map = rx + (xb * c_map - yb * s_map)
            y_map = ry + (xb * s_map + yb * c_map)

            # static? ignore
            if self.is_static_occupied_near(x_map, y_map):
                continue

            # unexpected: store for viz
            if len(self._last_unexpected_points_map) < max_pts:
                self._last_unexpected_points_map.append((x_map, y_map))

            d = point_to_polyline_distance(xb, yb, path_base)
            best_dist = min(best_dist, d)
            if d <= corridor_r:
                triggered = True

        return triggered, best_dist

    # -------------------------
    # Marker helpers
    # -------------------------
    def _make_marker(self, ns: str, mid: int, mtype: int) -> Marker:
        m = Marker()
        m.header.frame_id = self.get_parameter("map_frame").value
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = ns
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.lifetime = Duration(seconds=0.25).to_msg()
        return m

    def publish_lookahead_marker(self, x: float, y: float):
        m = self._make_marker("lookahead", 0, Marker.SPHERE)
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.orientation.w = 1.0
        m.scale.x = 0.10
        m.scale.y = 0.10
        m.scale.z = 0.10
        m.color.r = 0.0
        m.color.g = 1.0
        m.color.b = 0.0
        m.color.a = 1.0
        self.lookahead_marker_pub.publish(m)

    def publish_debug_markers(self):
        if not bool(self.get_parameter("publish_debug_markers").value):
            return
        pose = self.get_map_pose()
        if pose is None:
            return

        # 1) Path ahead centerline + corridor boundaries
        self._publish_path_corridor_markers(pose)

        # 2) Unexpected obstacle points
        self._publish_unexpected_points_marker()

        # 3) FTG chosen gap + direction (only meaningful when FTG has run)
        self._publish_ftg_gap_markers(pose)

    def _publish_path_corridor_markers(self, pose_xyyaw: Tuple[float, float, float]):
        pts = self._last_path_ahead_map
        if len(pts) < 2:
            return

        corridor_r = float(self.get_parameter("corridor_radius").value)

        # Centerline
        m_center = self._make_marker("path_center", 0, Marker.LINE_STRIP)
        m_center.scale.x = 0.03
        m_center.color.r = 1.0
        m_center.color.g = 1.0
        m_center.color.b = 1.0
        m_center.color.a = 1.0
        m_center.points = [Point(x=float(x), y=float(y), z=0.0) for (x, y) in pts]
        self.marker_pub.publish(m_center)

        # Left/right boundaries (simple normal offset per segment, averaged)
        left = []
        right = []
        for i in range(len(pts)):
            if i == 0:
                x0, y0 = pts[i]
                x1, y1 = pts[i + 1]
            elif i == len(pts) - 1:
                x0, y0 = pts[i - 1]
                x1, y1 = pts[i]
            else:
                x0, y0 = pts[i - 1]
                x1, y1 = pts[i + 1]
            dx = x1 - x0
            dy = y1 - y0
            n = math.hypot(dx, dy)
            if n < 1e-6:
                nx, ny = 0.0, 0.0
            else:
                # left normal
                nx = -dy / n
                ny = dx / n
            cx, cy = pts[i]
            left.append((cx + corridor_r * nx, cy + corridor_r * ny))
            right.append((cx - corridor_r * nx, cy - corridor_r * ny))

        m_left = self._make_marker("path_corridor", 1, Marker.LINE_STRIP)
        m_left.scale.x = 0.02
        m_left.color.r = 0.0
        m_left.color.g = 0.7
        m_left.color.b = 1.0
        m_left.color.a = 1.0
        m_left.points = [Point(x=float(x), y=float(y), z=0.0) for (x, y) in left]
        self.marker_pub.publish(m_left)

        m_right = self._make_marker("path_corridor", 2, Marker.LINE_STRIP)
        m_right.scale.x = 0.02
        m_right.color.r = 0.0
        m_right.color.g = 0.7
        m_right.color.b = 1.0
        m_right.color.a = 1.0
        m_right.points = [Point(x=float(x), y=float(y), z=0.0) for (x, y) in right]
        self.marker_pub.publish(m_right)

    def _publish_unexpected_points_marker(self):
        pts = self._last_unexpected_points_map
        m = self._make_marker("unexpected", 0, Marker.POINTS)
        m.scale.x = 0.06
        m.scale.y = 0.06
        m.color.r = 1.0
        m.color.g = 0.0
        m.color.b = 0.0
        m.color.a = 1.0
        m.points = [Point(x=float(x), y=float(y), z=0.0) for (x, y) in pts]
        self.marker_pub.publish(m)

    def _publish_ftg_gap_markers(self, pose_xyyaw: Tuple[float, float, float]):
        if self._last_chosen_angle_base is None or self._last_chosen_gap_angles_base is None:
            return

        rx, ry, yaw_map = pose_xyyaw
        a_base, b_base = self._last_chosen_gap_angles_base
        chosen = self._last_chosen_angle_base

        arc_r = float(self.get_parameter("debug_gap_arc_radius").value)
        # Create an arc with ~20 points
        n = 20
        angs = np.linspace(a_base, b_base, n)

        arc_pts = []
        for th in angs:
            # point in base
            xb = arc_r * math.cos(th)
            yb = arc_r * math.sin(th)
            # base -> map
            x_map = rx + xb * math.cos(yaw_map) - yb * math.sin(yaw_map)
            y_map = ry + xb * math.sin(yaw_map) + yb * math.cos(yaw_map)
            arc_pts.append((x_map, y_map))

        m_arc = self._make_marker("ftg_gap", 0, Marker.LINE_STRIP)
        m_arc.scale.x = 0.04
        m_arc.color.r = 1.0
        m_arc.color.g = 1.0
        m_arc.color.b = 0.0
        m_arc.color.a = 1.0
        m_arc.points = [Point(x=float(x), y=float(y), z=0.0) for (x, y) in arc_pts]
        self.marker_pub.publish(m_arc)

        # Chosen direction ray
        ray_len = 0.9
        xb2 = ray_len * math.cos(chosen)
        yb2 = ray_len * math.sin(chosen)
        x2 = rx + xb2 * math.cos(yaw_map) - yb2 * math.sin(yaw_map)
        y2 = ry + xb2 * math.sin(yaw_map) + yb2 * math.cos(yaw_map)

        m_ray = self._make_marker("ftg_choice", 0, Marker.LINE_STRIP)
        m_ray.scale.x = 0.05
        m_ray.color.r = 0.0
        m_ray.color.g = 1.0
        m_ray.color.b = 0.0
        m_ray.color.a = 1.0
        m_ray.points = [Point(x=float(rx), y=float(ry), z=0.0), Point(x=float(x2), y=float(y2), z=0.0)]
        self.marker_pub.publish(m_ray)

    # -------------------------
    # Command publish
    # -------------------------
    def publish_cmd(self, v: float, w: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.get_parameter("base_frame").value
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.cmd_pub.publish(msg)

    # -------------------------
    # Main control loop
    # -------------------------
    def control_loop(self):
        if self.latest_scan is None or not self.path:
            return

        pose = self.get_map_pose()
        if pose is None:
            return

        scan_frame = self.latest_scan.header.frame_id
        base_T_scan = self.get_base_T_frame(scan_frame)
        if base_T_scan is None:
            # no TF yet: pure pursuit only
            v_pp, w_pp, _, lookahead = self.compute_pure_pursuit(pose)
            if bool(self.get_parameter("publish_debug_markers").value):
                self.publish_lookahead_marker(lookahead[0], lookahead[1])
            self.publish_cmd(v_pp, w_pp)
            return

        # Pure Pursuit
        v_pp, w_pp, target_angle_pp_base, lookahead = self.compute_pure_pursuit(pose)
        if not self.path and v_pp == 0.0 and w_pp == 0.0:
            self.publish_cmd(0.0, 0.0)
            return

        if bool(self.get_parameter("publish_debug_markers").value):
            self.publish_lookahead_marker(lookahead[0], lookahead[1])

        # Gate activation
        triggered, dist_to_path = self.unexpected_obstacle_near_path(pose, self.latest_scan, base_T_scan)

        act_frames = int(self.get_parameter("activate_persistence_frames").value)
        clr_frames = int(self.get_parameter("deactivate_clear_frames").value)

        if triggered:
            self._active_count += 1
            self._clear_count = 0
        else:
            self._clear_count += 1
            self._active_count = 0

        prev_state = self.ftg_active
        if not self.ftg_active and self._active_count >= act_frames:
            self.ftg_active = True
        if self.ftg_active and self._clear_count >= clr_frames:
            self.ftg_active = False

        # Log state transitions
        if prev_state != self.ftg_active:
            if self.ftg_active:
                self.get_logger().warn(
                    f"FTG ACTIVATED: unexpected obstacle near path. "
                    f"min_dist_to_path={dist_to_path:.3f}m, corridor={float(self.get_parameter('corridor_radius').value):.3f}m, "
                    f"unexpected_pts={len(self._last_unexpected_points_map)}"
                )
            else:
                self.get_logger().info("FTG DEACTIVATED: path corridor clear of unexpected obstacles.")

        if not self.ftg_active:
            # Clear FTG visualization state when inactive
            self._last_chosen_gap_angles_base = None
            self._last_chosen_angle_base = None
            self.publish_cmd(v_pp, w_pp)
            return

        # Run FTG
        scan_yaw_in_base = base_T_scan[2]
        v_ftg, w_ftg, valid, chosen_angle_base, d_min_front, gap_angles_base = self.compute_ftg(
            self.latest_scan, target_angle_pp_base, scan_yaw_in_base
        )

        if not valid:
            self.get_logger().error("FTG valid gap not found: STOPPING.")
            self._last_chosen_gap_angles_base = None
            self._last_chosen_angle_base = None
            self.publish_cmd(0.0, 0.0)
            return

        # Save for debug markers
        self._last_chosen_gap_angles_base = gap_angles_base
        self._last_chosen_angle_base = chosen_angle_base

        # Blend
        alpha_base = 0.75
        corridor_r = float(self.get_parameter("corridor_radius").value)
        closeness = 0.0
        if math.isfinite(dist_to_path):
            closeness = 1.0 - clamp(dist_to_path / max(corridor_r, 1e-3), 0.0, 1.0)
        alpha = clamp(alpha_base + 0.20 * closeness, 0.0, 1.0)

        v = (1.0 - alpha) * v_pp + alpha * v_ftg
        w = (1.0 - alpha) * w_pp + alpha * w_ftg

        if d_min_front < 0.8:
            v *= 0.85

        self.publish_cmd(v, w)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitFTGController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
