#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Pose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
import heapq
import math

class AstarInflatedSmoothedPathPlanner(Node):
    def __init__(self):
        super().__init__('AstarInflatedSmoothedPathPlanner')
        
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
        
        self.map_sub = self.create_subscription(
            OccupancyGrid,
            '/map',
            self.map_callback,
            map_qos)
        self.get_logger().info('Subscribed to /map with TRANSIENT_LOCAL QoS')
        
        # Publishers
        self.path_pub = self.create_publisher(
            Path,
            '/planned_path',
            path_qos)
        self.get_logger().info('Publishing planned path to /planned_path')
        
        self.inflated_map_pub = self.create_publisher(
            OccupancyGrid,
            '/inflated_map',
            map_qos)
        self.get_logger().info('Publishing inflated map to /inflated_map')
        
        # Smoothed path publisher
        self.smoothed_path_pub = self.create_publisher(
            Path,
            '/smoothed_path',
            path_qos)
        self.get_logger().info('Publishing smoothed path to /smoothed_path')
        
        # Store current position, goal, and map
        self.current_pose = None
        self.latest_goal = None
        self.map_data = None
        self.inflated_map = None
        self.map_width = 0
        self.map_height = 0
        self.map_resolution = 0.0
        self.map_origin = None
        
        self.inflation_radius = 7
        
        self.get_logger().info('A* inflated and smoothed path planner node has started')

    def map_callback(self, msg):
        """Callback for map updates with obstacle inflation"""
        self.get_logger().info('Received map message from /map')
        
        self.map_width = msg.info.width
        self.map_height = msg.info.height
        self.map_resolution = msg.info.resolution
        self.map_origin = msg.info.origin
        
        # Convert 1D OccupancyGrid data to 2D array
        self.map_data = [[0 for _ in range(self.map_width)] for _ in range(self.map_height)]
        for y in range(self.map_height):
            for x in range(self.map_width):
                index = x + y * self.map_width
                value = msg.data[index]
                self.map_data[y][x] = 1 if value >= 50 else 0
        
        # Create and publish inflated map
        self.get_logger().info('Inflating map...')
        self.inflated_map = self.inflate_map(self.map_data, self.inflation_radius)
        self.get_logger().info('Publishing inflated map...')
        self.publish_inflated_map()
        
        self.get_logger().info(f'Map processed: {self.map_width}x{self.map_height}, '
                              f'resolution={self.map_resolution}m, '
                              f'inflation radius={self.inflation_radius} cells')

    def inflate_map(self, original_map, radius):
        """Inflate obstacles in the map by the given radius"""
        inflated = [[0 for _ in range(self.map_width)] for _ in range(self.map_height)]
        
        for y in range(self.map_height):
            for x in range(self.map_width):
                if original_map[y][x] == 1:
                    for dy in range(-radius, radius + 1):
                        for dx in range(-radius, radius + 1):
                            new_x = x + dx
                            new_y = y + dy
                            if (0 <= new_x < self.map_width and 0 <= new_y < self.map_height and
                                math.sqrt(dx**2 + dy**2) <= radius):
                                inflated[new_y][new_x] = 1
        
        return inflated

    def publish_inflated_map(self):
        """Publish the inflated map as an OccupancyGrid message"""
        if self.inflated_map is None:
            self.get_logger().warn('No inflated map to publish yet')
            return
        
        inflated_msg = OccupancyGrid()
        inflated_msg.header.stamp = self.get_clock().now().to_msg()
        inflated_msg.header.frame_id = 'map'
        inflated_msg.info.width = self.map_width
        inflated_msg.info.height = self.map_height
        inflated_msg.info.resolution = self.map_resolution
        inflated_msg.info.origin = self.map_origin
        
        # Convert 2D inflated map to 1D array (0 = free, 100 = occupied)
        inflated_msg.data = []
        for y in range(self.map_height):
            for x in range(self.map_width):
                value = 100 if self.inflated_map[y][x] == 1 else 0
                inflated_msg.data.append(value)
        
        self.inflated_map_pub.publish(inflated_msg)
        self.get_logger().info('Successfully published inflated map to /inflated_map')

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
        if self.inflated_map is None:
            self.get_logger().warn('No map received yet, cannot plan path')
            return

        self.latest_goal = msg.pose

        self.get_logger().info(f'Received new goal: '
                              f'x={self.latest_goal.position.x:.2f}, '
                              f'y={self.latest_goal.position.y:.2f}, '
                              f'z={self.latest_goal.position.z:.2f}')

        start = self.world_to_map(self.current_pose.position.x, self.current_pose.position.y)
        goal = self.world_to_map(self.latest_goal.position.x, self.latest_goal.position.y)
        
        path = self.a_star(start, goal)
        
        if path:
            # Smooth the path with Bézier curves
            smoothed_path = self.smooth_path_with_bezier(path)
            
            # Convert smoothed path back to world coordinates
            world_path = [self.map_to_world(x, y) for x, y in smoothed_path]
            
            self.get_logger().info('Smoothed path found: ' + ' -> '.join([f'({x:.2f}, {y:.2f})' for x, y in world_path]))
            self.publish_path(world_path)
            
            # Publish the smoothed path to the /smoothed_path topic
            self.publish_smoothed_path(world_path)
        else:
            self.get_logger().warn('No path found to goal')

    def world_to_map(self, x, y):
        """Convert world coordinates (meters) to map coordinates (grid cells)"""
        if self.map_origin is None or self.map_resolution == 0.0:
            return (0, 0)
        map_x = int((x - self.map_origin.position.x) / self.map_resolution)
        map_y = int((y - self.map_origin.position.y) / self.map_resolution)
        return (map_x, map_y)

    def map_to_world(self, map_x, map_y):
        """Convert map coordinates (grid cells) to world coordinates (meters)"""
        if self.map_origin is None or self.map_resolution == 0.0:
            return (0.0, 0.0)
        world_x = (map_x * self.map_resolution) + self.map_origin.position.x
        world_y = (map_y * self.map_resolution) + self.map_origin.position.y
        return (world_x, world_y)

    def heuristic(self, a, b):
        """Calculate Euclidean distance between two points"""
        return math.sqrt((a[0] - b[0]) ** 2 + (a[1] - b[1]) ** 2)

    def a_star(self, start, goal):
        """A* path planning algorithm using inflated map"""
        if not (0 <= start[0] < self.map_width and 0 <= start[1] < self.map_height) or \
           not (0 <= goal[0] < self.map_width and 0 <= goal[1] < self.map_height):
            self.get_logger().warn('Start or goal position out of map bounds')
            return None

        if self.inflated_map[start[1]][start[0]] == 1 or self.inflated_map[goal[1]][goal[0]] == 1:
            self.get_logger().warn('Start or goal position is in an inflated obstacle zone')
            return None

        open_set = [(0, start[0], start[1])]
        heapq.heapify(open_set)
        
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}

        while open_set:
            current_f, current_x, current_y = heapq.heappop(open_set)
            current = (current_x, current_y)

            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                return path[::-1]

            for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
                neighbor = (current_x + dx, current_y + dy)
                
                if not (0 <= neighbor[0] < self.map_width and 0 <= neighbor[1] < self.map_height):
                    continue
                if self.inflated_map[neighbor[1]][neighbor[0]] == 1:
                    continue

                tentative_g_score = g_score[current] + 1

                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor[0], neighbor[1]))

        return None  # No path found

    def bezier_curve(self, control_points, t):
        """Compute a point on a cubic Bézier curve for control points [P0, P1, P2, P3]"""
        p0, p1, p2, p3 = control_points
        x = (1 - t)**3 * p0[0] + 3 * (1 - t)**2 * t * p1[0] + 3 * (1 - t) * t**2 * p2[0] + t**3 * p3[0]
        y = (1 - t)**3 * p0[1] + 3 * (1 - t)**2 * t * p1[1] + 3 * (1 - t) * t**2 * p2[1] + t**3 * p3[1]
        return (x, y)

    def smooth_path_with_bezier(self, path, num_points=100):
        """Smooth the path using cubic Bézier curves between each set of 4 consecutive points"""
        smoothed_path = []

        for i in range(len(path) - 3):
            control_points = [path[i], path[i + 1], path[i + 2], path[i + 3]]
            for t in range(num_points):
                t = t / num_points
                smoothed_point = self.bezier_curve(control_points, t)
                smoothed_path.append(smoothed_point)

        smoothed_path.append(path[-2])
        smoothed_path.append(path[-1])

        return smoothed_path

    def publish_path(self, path):
        """Publish the raw path"""
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        
        for point in path:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = point[0]
            pose.pose.position.y = point[1]
            path_msg.poses.append(pose)
        
        self.path_pub.publish(path_msg)

    def publish_smoothed_path(self, path):
        """Publish the smoothed path"""
        smoothed_path_msg = Path()
        smoothed_path_msg.header.stamp = self.get_clock().now().to_msg()
        smoothed_path_msg.header.frame_id = 'map'
        
        for point in path:
            pose = PoseStamped()
            pose.header = smoothed_path_msg.header
            pose.pose.position.x = point[0]
            pose.pose.position.y = point[1]
            smoothed_path_msg.poses.append(pose)
        
        self.smoothed_path_pub.publish(smoothed_path_msg)


def main(args=None):
    rclpy.init(args=args)
    
    node = AstarInflatedSmoothedPathPlanner()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()