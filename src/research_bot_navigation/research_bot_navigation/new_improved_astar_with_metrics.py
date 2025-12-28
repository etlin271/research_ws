#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
import heapq
import math
import numpy as np


def distance_transform_full_m(occ_grid_2d: np.ndarray,
                              resolution_m: float,
                              occ_thresh: int = 50,
                              unknown_is_obstacle: bool = False) -> np.ndarray:
    """
    Full-grid distance-to-nearest-obstacle (meters) via multi-source Dijkstra (8-connected).
    occ_grid_2d: (H,W) values in [-1..100] (ROS OccupancyGrid-like values)
    Returns dist_m (H,W) float32, obstacle cells = 0.0, inf if no obstacles.
    """
    H, W = occ_grid_2d.shape
    dist = np.full((H, W), np.inf, dtype=np.float32)

    if unknown_is_obstacle:
        obs = (occ_grid_2d >= occ_thresh) | (occ_grid_2d < 0)
    else:
        obs = (occ_grid_2d >= occ_thresh)

    if not np.any(obs):
        return dist

    pq = []
    ys, xs = np.where(obs)
    for y, x in zip(ys.tolist(), xs.tolist()):
        dist[y, x] = 0.0
        pq.append((0.0, y, x))
    heapq.heapify(pq)

    s = float(resolution_m)
    s2 = s * math.sqrt(2.0)
    moves = [
        (-1,  0, s), (1,  0, s), (0, -1, s), (0,  1, s),
        (-1, -1, s2), (-1,  1, s2), (1, -1, s2), (1,  1, s2),
    ]

    while pq:
        d, y, x = heapq.heappop(pq)
        if d != dist[y, x]:
            continue
        for dy, dx, w in moves:
            ny, nx = y + dy, x + dx
            if 0 <= ny < H and 0 <= nx < W:
                nd = d + w
                if nd < dist[ny, nx]:
                    dist[ny, nx] = nd
                    heapq.heappush(pq, (nd, ny, nx))

    return dist


def inflate_binary_grid(binary_occ: np.ndarray, radius_cells: int) -> np.ndarray:
    """Inflate a binary occupancy grid (True=occupied) by radius_cells (disk)."""
    H, W = binary_occ.shape
    inflated = binary_occ.copy()
    r = int(radius_cells)
    if r <= 0:
        return inflated

    r2 = r * r
    ys, xs = np.where(binary_occ)
    for y, x in zip(ys.tolist(), xs.tolist()):
        y0 = max(0, y - r)
        y1 = min(H - 1, y + r)
        x0 = max(0, x - r)
        x1 = min(W - 1, x + r)
        for ny in range(y0, y1 + 1):
            dy = ny - y
            dy2 = dy * dy
            for nx in range(x0, x1 + 1):
                dx = nx - x
                if dx * dx + dy2 <= r2:
                    inflated[ny, nx] = True
    return inflated


class ImprovedAStarNavInflatedMetrics(Node):
    def __init__(self):
        super().__init__('new_improved_astar_with_metrics')  # keep your familiar node name

        # QoS profiles
        amcl_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        goal_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE
        )
        map_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL
        )
        path_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=10,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        # Subscribers
        self.amcl_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.amcl_callback, amcl_qos)
        self.goal_sub = self.create_subscription(PoseStamped, '/goal_pose', self.goal_callback, goal_qos)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)

        # Publishers
        self.path_pub = self.create_publisher(Path, '/planned_path', path_qos)
        self.inflated_map_pub = self.create_publisher(OccupancyGrid, '/inflated_map', map_qos)

        # State
        self.current_pose = None
        self.latest_goal = None
        self.map_width = 0
        self.map_height = 0
        self.map_resolution = 0.0
        self.map_origin = None

        # Planning inflated map (navigation)
        self.inflated_map_nav = None          # 0/1 list-of-lists
        self.distance_transform_local = None  # local DT in cells for cost shaping

        # Metrics DT (meters) computed from navigation-inflated obstacles
        self.dt_metrics_nav_infl_m = None

        # -------------------------
        # Parameters
        # -------------------------
        self.declare_parameter("occupied_thresh", 50)

        # NAV inflation used for planning & metrics (e.g., 5 cells => 0.25m at 0.05m res)
        self.declare_parameter("inflation_radius_cells_nav", 5)

        # Improved cost tuning
        self.declare_parameter("obstacle_penalty_factor", 2.0)

        # Path log control (optional)
        self.declare_parameter("log_full_path", False)
        self.declare_parameter("log_path_max_pts", 40)

        self.occupied_thresh = int(self.get_parameter("occupied_thresh").value)
        self.inflation_radius_cells_nav = int(self.get_parameter("inflation_radius_cells_nav").value)
        self.obstacle_penalty_factor = float(self.get_parameter("obstacle_penalty_factor").value)
        self.log_full_path = bool(self.get_parameter("log_full_path").value)
        self.log_path_max_pts = int(self.get_parameter("log_path_max_pts").value)

        self._printed_map_info_once = False
        self.get_logger().info(
            "Improved A* started: navigation inflation used for BOTH planning and metrics; critical nodes ignored."
        )

    def map_callback(self, msg: OccupancyGrid):
        self.map_width = msg.info.width
        self.map_height = msg.info.height
        self.map_resolution = msg.info.resolution
        self.map_origin = msg.info.origin

        occ_1d = np.array(msg.data, dtype=np.int16)
        occ_2d = occ_1d.reshape((self.map_height, self.map_width))

        # Raw obstacles (unknown treated as FREE)
        raw_occ_mask = (occ_2d >= self.occupied_thresh)

        # NAV inflation mask
        nav_mask = inflate_binary_grid(raw_occ_mask, self.inflation_radius_cells_nav)

        # Store NAV inflated map (0/1 list-of-lists)
        self.inflated_map_nav = [[1 if nav_mask[y, x] else 0 for x in range(self.map_width)]
                                 for y in range(self.map_height)]

        # Local DT (cells) for cost shaping (computed over nav-inflated map)
        self.distance_transform_local = self._local_distance_transform_cells(self.inflated_map_nav,
                                                                             self.inflation_radius_cells_nav)

        # Publish nav inflated map (0/100)
        self.publish_inflated_map_nav()

        # Metrics DT in meters based on NAV inflated obstacles
        nav_occ_values = np.where(nav_mask, 100, 0).astype(np.int16)
        self.dt_metrics_nav_infl_m = distance_transform_full_m(
            nav_occ_values,
            resolution_m=self.map_resolution,
            occ_thresh=50,
            unknown_is_obstacle=False
        )

        if not self._printed_map_info_once:
            self._printed_map_info_once = True
            ox = float(self.map_origin.position.x)
            oy = float(self.map_origin.position.y)
            nav_m = self.inflation_radius_cells_nav * self.map_resolution
            self.get_logger().info(
                f"[MAP INFO] size={self.map_width}x{self.map_height} res={self.map_resolution:.3f} "
                f"origin=({ox:.3f},{oy:.3f}) occ_thresh={self.occupied_thresh} | "
                f"nav_inflation={nav_m:.3f} m ({self.inflation_radius_cells_nav} cells)"
            )

    def _local_distance_transform_cells(self, inflated_map_01, radius_cells: int):
        """
        Local radius-limited distance transform in *cells* for planning preference.
        Returns 2D list distance in cells (>=0).
        """
        H = self.map_height
        W = self.map_width
        r = int(radius_cells)
        dt = [[float('inf') for _ in range(W)] for _ in range(H)]

        for y in range(H):
            for x in range(W):
                if inflated_map_01[y][x] == 1:
                    dt[y][x] = 0.0
                    continue
                min_d = float('inf')
                for dy in range(-r, r + 1):
                    for dx in range(-r, r + 1):
                        ny = y + dy
                        nx = x + dx
                        if 0 <= ny < H and 0 <= nx < W and inflated_map_01[ny][nx] == 1:
                            d = math.sqrt(dx * dx + dy * dy)
                            if d < min_d:
                                min_d = d
                dt[y][x] = min_d if min_d != float('inf') else float(r)
        return dt

    def publish_inflated_map_nav(self):
        if self.inflated_map_nav is None:
            return

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.info.width = self.map_width
        msg.info.height = self.map_height
        msg.info.resolution = self.map_resolution
        msg.info.origin = self.map_origin

        data = []
        for y in range(self.map_height):
            for x in range(self.map_width):
                data.append(100 if self.inflated_map_nav[y][x] == 1 else 0)
        msg.data = data
        self.inflated_map_pub.publish(msg)

    def amcl_callback(self, msg: PoseWithCovarianceStamped):
        self.current_pose = msg.pose.pose

    def goal_callback(self, msg: PoseStamped):
        if self.current_pose is None:
            self.get_logger().warn("No AMCL pose yet.")
            return
        if self.inflated_map_nav is None or self.dt_metrics_nav_infl_m is None:
            self.get_logger().warn("No map/metrics yet.")
            return

        self.latest_goal = msg.pose
        start = self.world_to_map(self.current_pose.position.x, self.current_pose.position.y)
        goal = self.world_to_map(self.latest_goal.position.x, self.latest_goal.position.y)

        path = self.a_star(start, goal)
        if not path:
            self.get_logger().warn("No path found.")
            return

        world_path = [self.map_to_world(x, y) for x, y in path]

        if self.log_full_path:
            self.get_logger().info("Path found: " + " -> ".join([f"({x:.2f}, {y:.2f})" for x, y in world_path]))
        else:
            self.get_logger().info("Path found: " + self._format_path_for_log(world_path, self.log_path_max_pts))

        self.publish_path(world_path)
        self.print_path_metrics(world_path)

    def _format_path_for_log(self, world_path, max_pts=40):
        n = len(world_path)
        if n <= max_pts:
            return " -> ".join([f"({x:.2f}, {y:.2f})" for x, y in world_path])
        k = max_pts // 2
        head = " -> ".join([f"({x:.2f}, {y:.2f})" for x, y in world_path[:k]])
        tail = " -> ".join([f"({x:.2f}, {y:.2f})" for x, y in world_path[-k:]])
        return f"{head} -> ... ({n} waypoints) ... -> {tail}"

    def world_to_map(self, x, y):
        if self.map_origin is None or self.map_resolution == 0.0:
            return (0, 0)
        mx = int((x - self.map_origin.position.x) / self.map_resolution)
        my = int((y - self.map_origin.position.y) / self.map_resolution)
        return (mx, my)

    def map_to_world(self, mx, my):
        if self.map_origin is None or self.map_resolution == 0.0:
            return (0.0, 0.0)
        wx = (mx * self.map_resolution) + self.map_origin.position.x
        wy = (my * self.map_resolution) + self.map_origin.position.y
        return (wx, wy)

    def heuristic(self, a, b):
        return math.hypot(a[0] - b[0], a[1] - b[1])

    def a_star(self, start, goal):
        if not (0 <= start[0] < self.map_width and 0 <= start[1] < self.map_height) or \
           not (0 <= goal[0] < self.map_width and 0 <= goal[1] < self.map_height):
            self.get_logger().warn("Start/goal out of bounds.")
            return None

        # Use NAV inflated map for collision checking
        if self.inflated_map_nav[start[1]][start[0]] == 1 or self.inflated_map_nav[goal[1]][goal[0]] == 1:
            self.get_logger().warn("Start or goal is in NAV inflated obstacle zone.")
            return None

        open_set = [(0.0, start[0], start[1])]
        heapq.heapify(open_set)

        came_from = {}
        g_score = {start: 0.0}

        while open_set:
            _, cx, cy = heapq.heappop(open_set)
            current = (cx, cy)

            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                return path[::-1]

            for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
                nx, ny = cx + dx, cy + dy
                neigh = (nx, ny)

                if not (0 <= nx < self.map_width and 0 <= ny < self.map_height):
                    continue
                if self.inflated_map_nav[ny][nx] == 1:
                    continue

                # improved cost: penalize being close to obstacles (local DT in cells computed on nav inflation)
                base_cost = 1.0
                dist_cells = float(self.distance_transform_local[ny][nx])
                obstacle_penalty = self.obstacle_penalty_factor * (1.0 / (dist_cells + 1.0))
                tentative_g = g_score[current] + base_cost + obstacle_penalty

                if neigh not in g_score or tentative_g < g_score[neigh]:
                    came_from[neigh] = current
                    g_score[neigh] = tentative_g
                    f = tentative_g + self.heuristic(neigh, goal)
                    heapq.heappush(open_set, (f, nx, ny))

        return None

    def publish_path(self, world_path):
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = "map"

        for x, y in world_path:
            ps = PoseStamped()
            ps.header = path_msg.header
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.position.z = 0.0
            ps.pose.orientation.w = 1.0
            path_msg.poses.append(ps)

        self.path_pub.publish(path_msg)
        self.get_logger().info("Published path to /planned_path")

    # -------------------------
    # Metrics (using NAV inflated DT)
    # -------------------------
    def _log_dt_stats(self):
        dt = self.dt_metrics_nav_infl_m
        if dt is None:
            self.get_logger().warn("[METRICS DT] dt_metrics_nav_infl_m is None.")
            return
        finite = np.isfinite(dt)
        cnt = int(np.count_nonzero(finite))
        total = int(self.map_width * self.map_height)
        if cnt > 0:
            mn = float(np.min(dt[finite]))
            mx = float(np.max(dt[finite]))
        else:
            mn = float("inf")
            mx = float("inf")
        nav_m = self.inflation_radius_cells_nav * self.map_resolution
        self.get_logger().info(
            f"[METRICS DT] (nav infl) finite_dt={cnt}/{total} min={mn:.3f} max={mx:.3f} "
            f"| nav_inflation={nav_m:.3f} m"
        )

    def compute_path_length_m(self, world_path):
        if not world_path or len(world_path) < 2:
            return 0.0
        length = 0.0
        for (x0, y0), (x1, y1) in zip(world_path[:-1], world_path[1:]):
            length += math.hypot(x1 - x0, y1 - y0)
        return float(length)

    def compute_clearance_metrics(self, world_path):
        """
        Clearance metrics from DT to NAV inflation boundary.
        Estimated true clearance adds nav_inflation_m.
        """
        dt = self.dt_metrics_nav_infl_m
        if dt is None or not world_path:
            return float("inf"), float("inf"), float("inf"), float("inf"), 0

        nav_infl_m = float(self.inflation_radius_cells_nav) * float(self.map_resolution)

        infl_vals = []
        true_vals = []
        oob = 0

        for (x, y) in world_path:
            mx, my = self.world_to_map(x, y)
            if not (0 <= mx < self.map_width and 0 <= my < self.map_height):
                oob += 1
                continue
            c_infl = float(dt[my, mx])
            if math.isfinite(c_infl):
                infl_vals.append(c_infl)
                true_vals.append(c_infl + nav_infl_m)

        if oob > 0:
            self.get_logger().warn(f"[METRICS] {oob}/{len(world_path)} waypoints out of map bounds.")

        if len(infl_vals) == 0:
            self.get_logger().warn("[METRICS] No finite clearance values from nav-infl DT.")
            return float("inf"), float("inf"), float("inf"), float("inf"), oob

        avg_infl = float(sum(infl_vals) / len(infl_vals))
        min_infl = float(min(infl_vals))
        avg_true = float(sum(true_vals) / len(true_vals))
        min_true = float(min(true_vals))

        return avg_infl, min_infl, avg_true, min_true, oob

    def print_path_metrics(self, world_path):
        self._log_dt_stats()

        path_len = self.compute_path_length_m(world_path)
        avg_infl, min_infl, avg_true, min_true, _ = self.compute_clearance_metrics(world_path)
        nav_infl_m = self.inflation_radius_cells_nav * self.map_resolution

        self.get_logger().info(
            f"[PATH METRICS] waypoints={len(world_path)} | length={path_len:.3f} m | "
            f"avg_clearance_infl(nav)={avg_infl:.3f} m | min_clearance_infl(nav)={min_infl:.3f} m | "
            f"est_true_avg≈{avg_true:.3f} m | est_true_min≈{min_true:.3f} m | "
            f"nav_inflation={nav_infl_m:.3f} m | critical_nodes=IGNORED"
        )


def main(args=None):
    rclpy.init(args=args)
    node = ImprovedAStarNavInflatedMetrics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
