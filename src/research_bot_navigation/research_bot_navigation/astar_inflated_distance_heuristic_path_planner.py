#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Pose
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
import heapq
import math
import time  # Added for computation time

class AstarInflatedDistanceHeuristicPathPlanner(Node):
    def __init__(self):
        super().__init__('AstarInflatedDistanceHeuristicPathPlanner')
        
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
        
        # Store current position, goal, and map
        self.current_pose = None
        self.latest_goal = None
        self.map_data = None
        self.inflated_map = None
        self.distance_transform = None
        self.map_width = 0
        self.map_height = 0
        self.map_resolution = 0.0
        self.map_origin = None
        
        self.inflation_radius = 7
        self.obstacle_penalty_factor = 2.0
        
        self.get_logger().info('A* inflated path planner node has started')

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
        
        # Create and publish inflated map with distance transform
        self.get_logger().info('Inflating map and computing distance transform...')
        self.inflated_map = self.inflate_map(self.map_data, self.inflation_radius)
        self.get_logger().info('Publishing inflated map...')
        self.publish_inflated_map()
        
        self.get_logger().info(f'Map processed: {self.map_width}x{self.map_height}, '
                      f'resolution={self.map_resolution}m, '
                      f'inflation radius={self.inflation_radius} cells')

    def inflate_map(self, original_map, radius):
        """Inflate obstacles and compute a distance transform."""
        inflated = [[0 for _ in range(self.map_width)] for _ in range(self.map_height)]
        self.distance_transform = [[float('inf') for _ in range(self.map_width)] for _ in range(self.map_height)]
        
        # Inflate obstacles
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

        # Compute distance transform
        for y in range(self.map_height):
            for x in range(self.map_width):
                if inflated[y][x] == 0:  # Only for free cells
                    min_dist = float('inf')
                    for dy in range(-radius, radius + 1):
                        for dx in range(-radius, radius + 1):
                            check_x = x + dx
                            check_y = y + dy
                            if (0 <= check_x < self.map_width and 0 <= check_y < self.map_height and
                                inflated[check_y][check_x] == 1):
                                dist = math.sqrt(dx**2 + dy**2)
                                min_dist = min(min_dist, dist)
                    self.distance_transform[y][x] = min_dist if min_dist != float('inf') else radius
        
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
        
        path, nodes_explored = self.a_star(start, goal)
        
        if path:
            world_path = [self.map_to_world(x, y) for x, y in path]
            self.get_logger().info('Path found: ' + ' -> '.join([f'({x:.2f}, {y:.2f})' for x, y in world_path]))
            
            # Calculate and log metrics
            nodes_near_obstacles = self.count_nodes_near_obstacles(path)
            path_length = self.calculate_path_length(path)
            total_nodes = len(path)
            avg_dist_to_obstacles = self.calculate_avg_dist_to_obstacles(path)
            self.get_logger().info(f'Path Metrics: '
                                 f'Nodes near obstacles: {nodes_near_obstacles}, '
                                 f'Path length: {path_length:.2f}m, '
                                 f'Total nodes: {total_nodes}, '
                                 f'Avg distance to obstacles: {avg_dist_to_obstacles:.2f}m, '
                                 f'Nodes explored: {nodes_explored}')
            
            self.publish_path(world_path)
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

    def count_nodes_near_obstacles(self, path):
        """Count how many nodes in the path are near obstacles (within 2 cells)."""
        count = 0
        for x, y in path:
            for dy in range(-2, 3):
                for dx in range(-2, 3):
                    check_x = x + dx
                    check_y = y + dy
                    if (0 <= check_x < self.map_width and 
                        0 <= check_y < self.map_height and 
                        self.map_data[check_y][check_x] == 1):
                        count += 1
                        break
        return count

    def calculate_path_length(self, path):
        """Calculate the total length of the path in meters."""
        length = 0.0
        for i in range(1, len(path)):
            x1, y1 = self.map_to_world(path[i-1][0], path[i-1][1])
            x2, y2 = self.map_to_world(path[i][0], path[i][1])
            length += math.sqrt((x2 - x1)**2 + (y2 - y1)**2)
        return length

    def calculate_avg_dist_to_obstacles(self, path):
        """Calculate the average minimum distance to hard obstacles in the original map."""
        total_dist = 0.0
        max_search_dist = math.sqrt(50) * self.map_resolution  # Max distance in 5-cell radius
        for x, y in path:
            min_dist = float('inf')
            for dy in range(-5, 6):  # Check within 5 cells
                for dx in range(-5, 6):
                    check_x = x + dx
                    check_y = y + dy
                    if (0 <= check_x < self.map_width and 
                        0 <= check_y < self.map_height and 
                        self.map_data[check_y][check_x] == 1):  # Use original map_data
                        dist = math.sqrt(dx**2 + dy**2) * self.map_resolution
                        min_dist = min(min_dist, dist)
            total_dist += min_dist if min_dist != float('inf') else max_search_dist
        return total_dist / len(path) if path else 0.0

    def a_star(self, start, goal):
        """A* path planning algorithm with preference for open spaces using distance transform."""
        start_time = time.time()  # Track computation time
        
        if not (0 <= start[0] < self.map_width and 0 <= start[1] < self.map_height) or \
           not (0 <= goal[0] < self.map_width and 0 <= goal[1] < self.map_height):
            self.get_logger().warn('Start or goal position out of map bounds')
            return None, 0

        if self.inflated_map[start[1]][start[0]] == 1 or self.inflated_map[goal[1]][goal[0]] == 1:
            self.get_logger().warn('Start or goal position is in an inflated obstacle zone')
            return None, 0

        open_set = [(0, start[0], start[1])]
        heapq.heapify(open_set)
        nodes_explored = 0  # Track nodes explored
        
        came_from = {}
        g_score = {start: 0}
        f_score = {start: self.heuristic(start, goal)}

        while open_set:
            current_f, current_x, current_y = heapq.heappop(open_set)
            current = (current_x, current_y)
            nodes_explored += 1  # Increment nodes explored

            if current == goal:
                path = []
                while current in came_from:
                    path.append(current)
                    current = came_from[current]
                path.append(start)
                path = path[::-1]
                comp_time = time.time() - start_time
                self.get_logger().info(f'A* Computation time: {comp_time:.4f}s')
                return path, nodes_explored

            for dx, dy in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
                neighbor = (current_x + dx, current_y + dy)
                
                if not (0 <= neighbor[0] < self.map_width and 0 <= neighbor[1] < self.map_height):
                    continue
                if self.inflated_map[neighbor[1]][neighbor[0]] == 1:
                    continue

                base_cost = 1
                dist_to_obstacle = self.distance_transform[neighbor[1]][neighbor[0]]
                obstacle_penalty = self.obstacle_penalty_factor * (1.0 / (dist_to_obstacle + 1))
                tentative_g_score = g_score[current] + base_cost + obstacle_penalty

                if neighbor not in g_score or tentative_g_score < g_score[neighbor]:
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g_score
                    f_score[neighbor] = tentative_g_score + self.heuristic(neighbor, goal)
                    heapq.heappush(open_set, (f_score[neighbor], neighbor[0], neighbor[1]))

        comp_time = time.time() - start_time
        self.get_logger().info(f'A* Computation time (no path found): {comp_time:.4f}s')
        self.get_logger().info(f'Nodes explored (no path): {nodes_explored}')
        return None, nodes_explored

    def publish_path(self, world_path):
        """Publish the planned path as a nav_msgs/Path message"""
        path_msg = Path()
        path_msg.header.stamp = self.get_clock().now().to_msg()
        path_msg.header.frame_id = 'map'
        
        for x, y in world_path:
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            path_msg.poses.append(pose)
        
        self.path_pub.publish(path_msg)
        self.get_logger().info('Published path to /planned_path')

def main(args=None):
    rclpy.init(args=args)
    
    node = AstarInflatedDistanceHeuristicPathPlanner()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()