#!/usr/bin/env python3
import math
from typing import List, Tuple, Optional, Dict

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
        self.declare_parameter("pp_linear_speed", 0.25)
        self.declare_parameter("pp_kp_angular", 2.0)
        self.declare_parameter("max_angular_speed", 1.0)

        # Path corridor gating
        self.declare_parameter("path_ahead_length", 1.6)
        self.declare_parameter("corridor_radius", 0.25)
        self.declare_parameter("front_fov_deg", 120.0)

        # Static map classification
        self.declare_parameter("occupied_thresh", 50)
        self.declare_parameter("static_inflate_radius", 0.15)

        # FTG core
        self.declare_parameter("bubble_radius", 0.35) # 0.32 WORKED REAL GOOD
        self.declare_parameter("free_threshold", 1.0)
        self.declare_parameter("front_corridor_half_angle", 0.55)  # radians, BASE frame
        self.declare_parameter("stop_distance", 0.40)
        self.declare_parameter("ftg_kp_steer", 1.8) #1.6 WORKED GOOD
        self.declare_parameter("ftg_max_speed", 0.25)
        self.declare_parameter("ftg_min_speed", 0.05)
        self.declare_parameter("ftg_smooth_window", 7)
        self.declare_parameter("score_w_clearance", 3.3) # 2.0 WORKED REAL GOOD 2.5 ALSO WORKED
        self.declare_parameter("score_w_align", 1.0)

        # Mode persistence
        self.declare_parameter("activate_persistence_frames", 3)
        self.declare_parameter("deactivate_clear_frames", 10)

        # -------------------------
        # NEW: Map-aware FTG (Level 1 soft penalty)
        # -------------------------
        self.declare_parameter("use_map_gap_check", True)
        self.declare_parameter("map_unknown_is_occupied", True)
        self.declare_parameter("map_gap_ray_len", 0.9)     # meters
        self.declare_parameter("map_gap_samples", 12)      # samples along ray
        self.declare_parameter("score_w_map_open", 2.0)    # added to FTG score 1.2 WORKED/OG
        self.declare_parameter("map_gap_top_k", 25)        # only compute map score for top-K laser candidates

        # -------------------------
        # NEW: Passing mode (side clearance latch)
        # -------------------------
        self.declare_parameter("pass_clear_dist", 0.32)          # m; side must be farther than this
        self.declare_parameter("pass_clear_frames", 20)          # consecutive control cycles 10 WORKED
        self.declare_parameter("side_wedge_front_deg", 70.0)     # degrees
        self.declare_parameter("side_wedge_back_deg", 140.0)     # degrees
        self.declare_parameter("side_consider_max_range", 1.0)   # m; ignore far returns for pass-clear check

        # -------------------------
        # NEW: Mandatory commit range (no side flip)
        # -------------------------
        self.declare_parameter("commit_distance", 0.8)          # m; when dynamic obstacle is this close, lock side 0.60 WORKEDD 0.75 WORKED RECENT
        self.declare_parameter("commit_angle_weight", 0.99)       # prefer staying near the committed angle (reduces wobble) 0.8 WORKEDD 0.92 WORKED RECENT

        # Debug visualization controls
        self.declare_parameter("publish_debug_markers", True)
        self.declare_parameter("debug_publish_rate_hz", 10.0)
        self.declare_parameter("debug_max_unexpected_points", 200)
        self.declare_parameter("debug_gap_arc_radius", 1.0)  # meters in base, then projected into map
        self.declare_parameter("debug_publish_map_samples", True)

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

        # Passing / commit state
        self._commit_active = False
        self._commit_sign = 0              # +1 left, -1 right, 0 none
        self._commit_angle_base = 0.0      # angle we committed to (base frame)
        self._pass_clear_count = 0
        self._last_pass_side_clear = True

        # Latest debug artifacts
        self._last_unexpected_points_map: List[Tuple[float, float]] = []
        self._last_path_ahead_map: List[Tuple[float, float]] = []
        self._last_chosen_gap_angles_base: Optional[Tuple[float, float]] = None  # (a_base, b_base)
        self._last_chosen_angle_base: Optional[float] = None
        self._last_chosen_map_open: Optional[float] = None
        self._last_map_sample_points: List[Tuple[float, float]] = []  # map frame samples for chosen angle
        self._last_dynamic_min_range: float = float("inf")
        self._last_dynamic_nearest_yb: float = 0.0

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
    # Map classification + map-openness scoring
    # -------------------------
    def _map_cell(self, mx: int, my: int) -> Optional[int]:
        if self.map_np is None:
            return None
        if mx < 0 or my < 0 or mx >= self.map_w or my >= self.map_h:
            return None
        return int(self.map_np[my, mx])

    def is_static_occupied_near(self, x_map: float, y_map: float) -> bool:
        """
        Used for classifying laser points as "static" vs "unexpected".
        """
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

    def map_is_occupied(self, x_map: float, y_map: float) -> bool:
        """
        Used for 'is this heading open on static map?' (map gap check).
        Treat OOB as occupied.
        """
        if self.map_np is None or self.map is None or self.map_res <= 0:
            return False

        mx = int((x_map - self.map_origin_x) / self.map_res)
        my = int((y_map - self.map_origin_y) / self.map_res)
        if mx < 0 or my < 0 or mx >= self.map_w or my >= self.map_h:
            return True

        val = int(self.map_np[my, mx])
        if val < 0:
            return bool(self.get_parameter("map_unknown_is_occupied").value)

        occ_thresh = int(self.get_parameter("occupied_thresh").value)
        return val >= occ_thresh

    def map_openness_along_heading(
        self,
        pose_xyyaw: Tuple[float, float, float],
        theta_base: float,
        ray_len: float,
        samples: int,
    ) -> Tuple[float, List[Tuple[float, float]]]:
        """
        Returns openness in [0,1] and list of sampled points in map frame.
        1.0 means all samples were free; 0.0 means blocked immediately.
        """
        if self.map_np is None or self.map is None or self.map_res <= 0:
            return 1.0, []

        rx, ry, yaw_map = pose_xyyaw
        heading = yaw_map + theta_base

        pts = []
        free_count = 0
        for i in range(1, samples + 1):
            d = (i / float(samples)) * ray_len
            x = rx + d * math.cos(heading)
            y = ry + d * math.sin(heading)
            pts.append((x, y))
            if self.map_is_occupied(x, y):
                break
            free_count += 1

        return free_count / float(samples), pts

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
        self._last_path_ahead_map = pts_map[:]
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

    def compute_ftg(
        self,
        pose_xyyaw: Tuple[float, float, float],
        scan: LaserScan,
        target_angle_pp_base: float,
        scan_yaw_in_base: float,
        commit_sign: int,
        commit_angle_base: float,
    ):
        """
        Returns:
          v_ftg, w_ftg, valid,
          chosen_angle_base,
          d_min_front,
          gap_angles_base (a_base, b_base),
          chosen_map_open (or None)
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

        use_map = bool(self.get_parameter("use_map_gap_check").value)
        map_ray_len = float(self.get_parameter("map_gap_ray_len").value)
        map_samples = int(self.get_parameter("map_gap_samples").value)
        w_map = float(self.get_parameter("score_w_map_open").value)
        top_k = int(self.get_parameter("map_gap_top_k").value)
        commit_w = float(self.get_parameter("commit_angle_weight").value)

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
            return 0.0, 0.0, False, 0.0, d_min_front, None, None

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
                return 0.0, 0.0, False, 0.0, d_min_front, None, None

        free_idx = np.where(free)[0]
        splits = np.where(np.diff(free_idx) > 1)[0]
        segments = []
        start = 0
        for s in splits:
            segments.append((free_idx[start], free_idx[s]))
            start = s + 1
        segments.append((free_idx[start], free_idx[-1]))

        # Choose a segment (gap) by width and PP alignment
        best_seg = None
        best_score = -1e9
        for a, b in segments:
            width = b - a + 1
            mid = (a + b) // 2
            seg_angle_base = float(angles_base[mid])
            align_pen = abs(wrap_angle(seg_angle_base - target_angle_pp_base))

            # If committed to a side, heavily discourage gaps whose center is opposite sign
            if commit_sign != 0 and seg_angle_base * float(commit_sign) < 0.0:
                # still allow if nothing else exists, but penalize strongly
                score = float(width) - 10.0 * align_pen - 50.0
            else:
                score = float(width) - 10.0 * align_pen

            if score > best_score:
                best_score = score
                best_seg = (a, b)

        if best_seg is None:
            return 0.0, 0.0, False, 0.0, d_min_front, None, None

        a, b = best_seg
        idxs = np.arange(a, b + 1, dtype=np.int32)
        seg_ranges = ranges[idxs]
        seg_angles_base = angles_base[idxs]

        # Base FTG score from laser clearance + PP alignment
        clear_norm = np.clip(seg_ranges / max(rmax, 1e-3), 0.0, 1.0)
        ang_diff = np.abs(np.arctan2(np.sin(seg_angles_base - target_angle_pp_base),
                                     np.cos(seg_angles_base - target_angle_pp_base)))
        align_norm = 1.0 - np.clip(ang_diff / math.pi, 0.0, 1.0)
        score0 = w_clear * clear_norm + w_align * align_norm

        # If committed, restrict candidates to that side
        if commit_sign != 0:
            side_mask = (seg_angles_base * float(commit_sign)) >= 0.0
            if np.any(side_mask):
                idxs_side = idxs[side_mask]
                angles_side = seg_angles_base[side_mask]
                score0_side = score0[side_mask]
            else:
                # fallback if no candidate matches
                idxs_side = idxs
                angles_side = seg_angles_base
                score0_side = score0
        else:
            idxs_side = idxs
            angles_side = seg_angles_base
            score0_side = score0

        # Pick top-K by base score, then apply map openness (optional) + commit-angle penalty
        K = max(1, min(top_k, int(idxs_side.shape[0])))
        top_idx_local = np.argpartition(-score0_side, K - 1)[:K]
        cand_scan_idxs = idxs_side[top_idx_local]
        cand_angles = angles_side[top_idx_local]
        cand_base_scores = score0_side[top_idx_local]

        best_final = -1e9
        chosen_scan_idx = int(cand_scan_idxs[0])
        chosen_angle_base = float(cand_angles[0])
        chosen_map_open = None
        chosen_sample_pts = []

        for si, th, s0 in zip(cand_scan_idxs, cand_angles, cand_base_scores):
            final = float(s0)

            # If committed, prefer staying near committed angle (reduces wobble)
            if commit_sign != 0:
                dth = abs(wrap_angle(float(th) - float(commit_angle_base)))
                # normalize to [0,1] over pi
                stay = 1.0 - clamp(dth / math.pi, 0.0, 1.0)
                final += commit_w * stay

            # Map openness (soft bias)
            if use_map and (self.map_np is not None) and (self.map is not None) and (self.map_res > 0):
                open_frac, pts = self.map_openness_along_heading(pose_xyyaw, float(th), map_ray_len, map_samples)
                final += w_map * float(open_frac)

                # Keep best's debug points
                if final > best_final:
                    chosen_map_open = float(open_frac)
                    chosen_sample_pts = pts

            if final > best_final:
                best_final = final
                chosen_scan_idx = int(si)
                chosen_angle_base = float(th)

        self._last_map_sample_points = chosen_sample_pts[:] if chosen_sample_pts else []

        w_ftg = clamp(kp_steer * chosen_angle_base, -max_w, max_w)

        # Speed scaling with front clearance
        d_hi = max(1.2, stop_dist + 0.1)
        frac = clamp((d_min_front - stop_dist) / (d_hi - stop_dist), 0.0, 1.0)
        v_base = v_min + frac * (v_max - v_min)

        # Reduce speed when turning hard
        turn_scale = 1.0 - clamp(abs(w_ftg) / max(max_w, 1e-3), 0.0, 1.0) * 0.7
        v_ftg = clamp(v_base * turn_scale, 0.0, v_max)

        gap_angles_base = (float(angles_base[a]), float(angles_base[b]))
        return v_ftg, w_ftg, True, chosen_angle_base, d_min_front, gap_angles_base, chosen_map_open

    # -------------------------
    # Activation gate + capture unexpected points for debug + dynamic obstacle proximity
    # -------------------------
    def unexpected_obstacle_near_path(
        self,
        pose_xyyaw: Tuple[float, float, float],
        scan: LaserScan,
        base_T_scan: Tuple[float, float, float]
    ) -> Tuple[bool, float, float, float]:
        """
        Returns:
          triggered (unexpected obstacle within corridor)
          min_dist_to_path (in BASE frame)
          min_unexpected_range (distance to nearest unexpected point, BASE frame)
          nearest_unexpected_yb (y in BASE frame of nearest unexpected point; used for tie-break)
        Also stores unexpected points (map frame) for visualization.
        """
        self._last_unexpected_points_map = []
        self._last_dynamic_min_range = float("inf")
        self._last_dynamic_nearest_yb = 0.0

        if self.map_np is None or self.map is None:
            return False, float("inf"), float("inf"), 0.0

        path_base = self.get_path_ahead_base(pose_xyyaw)
        if len(path_base) < 2:
            return False, float("inf"), float("inf"), 0.0

        corridor_r = float(self.get_parameter("corridor_radius").value)
        fov_deg = float(self.get_parameter("front_fov_deg").value)
        half_fov = math.radians(max(10.0, min(180.0, fov_deg)) / 2.0)

        ranges = np.array(scan.ranges, dtype=np.float32)
        rmin = float(scan.range_min)
        rmax = float(scan.range_max)
        ranges = np.nan_to_num(ranges, nan=rmax, posinf=rmax, neginf=rmin)
        ranges = np.clip(ranges, rmin, rmax)

        angles_scan = scan.angle_min + np.arange(len(ranges), dtype=np.float32) * scan.angle_increment

        mask = (
            (angles_scan >= -half_fov) & (angles_scan <= half_fov) &
            (ranges > (rmin + 1e-3)) & (ranges < (rmax - 1e-3))
        )
        idxs = np.where(mask)[0]
        if idxs.size == 0:
            return False, float("inf"), float("inf"), 0.0

        # downsample a bit
        step = 2 if idxs.size > 600 else 1
        idxs = idxs[::step]

        rx, ry, yaw_map = pose_xyyaw
        c_map = math.cos(yaw_map)
        s_map = math.sin(yaw_map)

        tx, ty, yaw_scan_in_base = base_T_scan

        best_dist_to_path = float("inf")
        triggered = False

        max_pts = int(self.get_parameter("debug_max_unexpected_points").value)

        for i in idxs:
            r = float(ranges[i])
            a = float(angles_scan[i])

            # point in scan frame
            xs = r * math.cos(a)
            ys = r * math.sin(a)

            # scan -> base
            xb, yb = self.transform_point_2d(xs, ys, tx, ty, yaw_scan_in_base)
            if xb <= 0.0:
                continue

            # base -> map
            x_map = rx + (xb * c_map - yb * s_map)
            y_map = ry + (xb * s_map + yb * c_map)

            # If near static occupancy, consider it static and ignore for dynamic triggering
            if self.is_static_occupied_near(x_map, y_map):
                continue

            # unexpected: store for viz
            if len(self._last_unexpected_points_map) < max_pts:
                self._last_unexpected_points_map.append((x_map, y_map))

            # dynamic proximity (for commit)
            rr = math.hypot(xb, yb)
            if rr < self._last_dynamic_min_range:
                self._last_dynamic_min_range = rr
                self._last_dynamic_nearest_yb = yb

            # distance to planned path corridor (base)
            d = point_to_polyline_distance(xb, yb, path_base)
            if d < best_dist_to_path:
                best_dist_to_path = d
            if d <= corridor_r:
                triggered = True

        return triggered, best_dist_to_path, self._last_dynamic_min_range, self._last_dynamic_nearest_yb

    # -------------------------
    # Passing mode side-clear check
    # -------------------------
    def min_range_in_wedge(
        self,
        scan: LaserScan,
        scan_yaw_in_base: float,
        a0: float,
        a1: float,
        consider_max: float
    ) -> float:
        """
        Returns min range (meters) inside angle wedge [a0,a1] (BASE frame).
        consider_max filters out far returns (walls far away).
        """
        ranges = np.array(scan.ranges, dtype=np.float32)
        rmin = float(scan.range_min)
        rmax = float(scan.range_max)
        ranges = np.nan_to_num(ranges, nan=rmax, posinf=rmax, neginf=rmin)
        ranges = np.clip(ranges, rmin, rmax)

        angles_scan = scan.angle_min + np.arange(len(ranges), dtype=np.float32) * scan.angle_increment
        angles_base = np.arctan2(np.sin(angles_scan + scan_yaw_in_base),
                                 np.cos(angles_scan + scan_yaw_in_base))

        # assume a0 < a1 and no wrap; our wedges won't wrap
        mask = (angles_base >= a0) & (angles_base <= a1) & (ranges < consider_max)
        if not np.any(mask):
            return float("inf")
        return float(np.min(ranges[mask]))

    def update_passing_state(self, scan: LaserScan, scan_yaw_in_base: float) -> Dict[str, float]:
        """
        Updates self._pass_clear_count and returns debug values.
        Passing completion requires the committed-side opposite wedge to be clear for N frames.
        """
        pass_clear_dist = float(self.get_parameter("pass_clear_dist").value)
        need_frames = int(self.get_parameter("pass_clear_frames").value)
        front_deg = float(self.get_parameter("side_wedge_front_deg").value)
        back_deg = float(self.get_parameter("side_wedge_back_deg").value)
        consider_max = float(self.get_parameter("side_consider_max_range").value)

        aL0, aL1 = math.radians(front_deg), math.radians(back_deg)
        aR0, aR1 = -math.radians(back_deg), -math.radians(front_deg)

        d_left = self.min_range_in_wedge(scan, scan_yaw_in_base, aL0, aL1, consider_max)
        d_right = self.min_range_in_wedge(scan, scan_yaw_in_base, aR0, aR1, consider_max)

        pass_ok = True
        if self._commit_active and self._commit_sign != 0:
            # If passing left (+), obstacle expected on right side -> ensure right wedge clear
            if self._commit_sign > 0:
                pass_ok = (d_right > pass_clear_dist)
            else:
                pass_ok = (d_left > pass_clear_dist)

        if pass_ok:
            self._pass_clear_count += 1
        else:
            self._pass_clear_count = 0

        pass_complete = (not self._commit_active) or (self._pass_clear_count >= need_frames)
        self._last_pass_side_clear = pass_ok

        return {
            "d_left": d_left,
            "d_right": d_right,
            "pass_ok": 1.0 if pass_ok else 0.0,
            "pass_count": float(self._pass_clear_count),
            "pass_need": float(need_frames),
            "pass_complete": 1.0 if pass_complete else 0.0,
        }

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

        self._publish_path_corridor_markers()
        self._publish_unexpected_points_marker()
        self._publish_ftg_gap_markers(pose)
        self._publish_map_sample_points_marker()

    def _publish_path_corridor_markers(self):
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

        # Left/right boundaries (simple normal offset per waypoint)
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
        n = 20
        angs = np.linspace(a_base, b_base, n)

        arc_pts = []
        for th in angs:
            xb = arc_r * math.cos(th)
            yb = arc_r * math.sin(th)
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
        ray_len = float(self.get_parameter("map_gap_ray_len").value)
        xb2 = ray_len * math.cos(chosen)
        yb2 = ray_len * math.sin(chosen)
        x2 = rx + xb2 * math.cos(yaw_map) - yb2 * math.sin(yaw_map)
        y2 = ry + xb2 * math.sin(yaw_map) + yb2 * math.cos(yaw_map)

        m_ray = self._make_marker("ftg_choice", 0, Marker.LINE_STRIP)
        m_ray.scale.x = 0.05
        if self._commit_active:
            # committed: magenta-ish
            m_ray.color.r = 1.0
            m_ray.color.g = 0.0
            m_ray.color.b = 1.0
        else:
            m_ray.color.r = 0.0
            m_ray.color.g = 1.0
            m_ray.color.b = 0.0
        m_ray.color.a = 1.0
        m_ray.points = [Point(x=float(rx), y=float(ry), z=0.0), Point(x=float(x2), y=float(y2), z=0.0)]
        self.marker_pub.publish(m_ray)

    def _publish_map_sample_points_marker(self):
        if not bool(self.get_parameter("debug_publish_map_samples").value):
            return
        pts = self._last_map_sample_points
        if not pts:
            return
        m = self._make_marker("map_gap_samples", 0, Marker.POINTS)
        m.scale.x = 0.05
        m.scale.y = 0.05
        m.color.r = 0.0
        m.color.g = 0.6
        m.color.b = 1.0
        m.color.a = 1.0
        m.points = [Point(x=float(x), y=float(y), z=0.0) for (x, y) in pts]
        self.marker_pub.publish(m)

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

        # Activation gating (unexpected obstacles near path) + dynamic nearest range
        triggered, dist_to_path, dyn_min_range, dyn_nearest_yb = self.unexpected_obstacle_near_path(
            pose, self.latest_scan, base_T_scan
        )

        # Persistence counters (BUT: passing/commit can override deactivation)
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

        # NOTE: deactivation is handled after passing/commit logic below

        # State transition logs
        if prev_state != self.ftg_active and self.ftg_active:
            self.get_logger().warn(
                f"FTG ACTIVATED (latched): min_dist_to_path={dist_to_path:.3f}m, "
                f"corridor={float(self.get_parameter('corridor_radius').value):.3f}m, "
                f"unexpected_pts={len(self._last_unexpected_points_map)}"
            )

        if not self.ftg_active:
            self._commit_active = False
            self._commit_sign = 0
            self._pass_clear_count = 0
            self._last_chosen_gap_angles_base = None
            self._last_chosen_angle_base = None
            self._last_chosen_map_open = None
            self._last_map_sample_points = []
            self.publish_cmd(v_pp, w_pp)
            return

        # Run FTG
        scan_yaw_in_base = base_T_scan[2]

        # Update passing latch (uses committed side if active)
        pass_dbg = self.update_passing_state(self.latest_scan, scan_yaw_in_base)
        pass_complete = bool(pass_dbg["pass_complete"] > 0.5)

        # Mandatory commit: if close enough to dynamic obstacle, commit to a side and hold until pass_complete
        commit_distance = float(self.get_parameter("commit_distance").value)
        if (not self._commit_active) and math.isfinite(dyn_min_range) and (dyn_min_range <= commit_distance):
            # We'll commit to the side suggested by FTG choice for this cycle
            # (If FTG fails, we won't commit.)
            self._commit_active = True
            self._pass_clear_count = 0
            # commit_sign determined after we compute chosen angle, but we can pre-bias using dyn_nearest_yb:
            # if obstacle is on left (yb>0), prefer passing right (-1), and vice versa.
            self._commit_sign = 0
            if abs(dyn_nearest_yb) > 1e-3:
                self._commit_sign = -1 if dyn_nearest_yb > 0.0 else 1

            self.get_logger().warn(
                f"[COMMIT ARM] dynamic_min_range={dyn_min_range:.3f}m <= commit_distance={commit_distance:.3f}m "
                f"(prebias={'RIGHT' if self._commit_sign<0 else 'LEFT' if self._commit_sign>0 else 'NONE'})"
            )

        v_ftg, w_ftg, valid, chosen_angle_base, d_min_front, gap_angles_base, chosen_map_open = self.compute_ftg(
            pose,
            self.latest_scan,
            target_angle_pp_base,
            scan_yaw_in_base,
            self._commit_sign,
            self._commit_angle_base,
        )

        if not valid:
            self.get_logger().error("FTG valid gap not found: STOPPING.")
            self._last_chosen_gap_angles_base = None
            self._last_chosen_angle_base = None
            self._last_chosen_map_open = None
            self._last_map_sample_points = []
            self.publish_cmd(0.0, 0.0)
            return

        # If we armed commit this cycle and didn't have a sign yet, set from chosen direction
        if self._commit_active and self._commit_sign == 0:
            if abs(chosen_angle_base) > 1e-3:
                self._commit_sign = 1 if chosen_angle_base > 0.0 else -1
            else:
                # fallback: use dyn_nearest_yb
                self._commit_sign = -1 if dyn_nearest_yb > 0.0 else 1

        # If commit is active and commit_angle not set yet, latch it now
        if self._commit_active and abs(self._commit_angle_base) < 1e-6:
            self._commit_angle_base = float(chosen_angle_base)
            self.get_logger().warn(
                f"[COMMIT LOCK] side={'LEFT' if self._commit_sign>0 else 'RIGHT'} "
                f"angle_base={self._commit_angle_base:+.3f} rad "
                f"(dyn_min_range={dyn_min_range:.3f}m)"
            )

        # Save debug markers
        self._last_chosen_gap_angles_base = gap_angles_base
        self._last_chosen_angle_base = chosen_angle_base
        self._last_chosen_map_open = chosen_map_open

        # Decide if FTG is allowed to deactivate
        # Rule: if we are committed (passing mode), we DO NOT allow FTG to turn off until pass_complete.
        if self._commit_active and not pass_complete:
            # force FTG active regardless of clear_count
            if not triggered and self._clear_count >= clr_frames:
                # we would have deactivated, but pass latch holds us
                self.get_logger().info(
                    f"[PASS HOLD] Holding FTG until obstacle fully passed. "
                    f"side={'LEFT' if self._commit_sign>0 else 'RIGHT'} "
                    f"dL={pass_dbg['d_left']:.2f} dR={pass_dbg['d_right']:.2f} "
                    f"count={int(pass_dbg['pass_count'])}/{int(pass_dbg['pass_need'])}"
                )
        else:
            # If pass complete, release commit and allow deactivation normally
            if self._commit_active and pass_complete:
                self.get_logger().info(
                    f"[PASS COMPLETE] Releasing commit. "
                    f"side={'LEFT' if self._commit_sign>0 else 'RIGHT'} "
                    f"dL={pass_dbg['d_left']:.2f} dR={pass_dbg['d_right']:.2f}"
                )
                self._commit_active = False
                self._commit_sign = 0
                self._commit_angle_base = 0.0
                self._pass_clear_count = 0

            # normal deactivation condition
            if self.ftg_active and self._clear_count >= clr_frames:
                self.ftg_active = False

        # If FTG was deactivated above, go PP
        if not self.ftg_active:
            self.get_logger().info("FTG DEACTIVATED: corridor clear and not passing.")
            self._last_chosen_gap_angles_base = None
            self._last_chosen_angle_base = None
            self._last_chosen_map_open = None
            self._last_map_sample_points = []
            self.publish_cmd(v_pp, w_pp)
            return

        # -------------------------
        # Command blending logic
        # -------------------------
        # While committed (passing), DO NOT blend back toward PP (prevents "turn back into obstacle").
        if self._commit_active:
            alpha = 1.0
        else:
            # otherwise blend based on closeness to corridor
            alpha_base = 0.75
            corridor_r = float(self.get_parameter("corridor_radius").value)
            closeness = 0.0
            if math.isfinite(dist_to_path):
                closeness = 1.0 - clamp(dist_to_path / max(corridor_r, 1e-3), 0.0, 1.0)
            alpha = clamp(alpha_base + 0.20 * closeness, 0.0, 1.0)

        v = (1.0 - alpha) * v_pp + alpha * v_ftg
        w = (1.0 - alpha) * w_pp + alpha * w_ftg

        # Extra caution near obstacles
        if d_min_front < 0.8:
            v *= 0.85

        # Useful periodic debug info (not every tick unless you want)
        if self._commit_active:
            self.get_logger().debug(
                f"[PASSING] side={'LEFT' if self._commit_sign>0 else 'RIGHT'} "
                f"dyn_min={dyn_min_range:.2f}m map_open={self._last_chosen_map_open if self._last_chosen_map_open is not None else -1:.2f} "
                f"dL={pass_dbg['d_left']:.2f} dR={pass_dbg['d_right']:.2f} "
                f"count={int(pass_dbg['pass_count'])}/{int(pass_dbg['pass_need'])}"
            )

        self.publish_cmd(v, w)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitFTGController()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
