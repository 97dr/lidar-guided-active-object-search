"""Autonomous search node consuming only LaserScan and Odometry."""
import math
import time

from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from .search import Belief, Scan, rotate, wrap


class SearchNode(Node):
    def __init__(self):
        super().__init__('active_lidar_search')
        self.declare_parameter('max_viewpoints', 12)
        self.maximum = self.get_parameter('max_viewpoints').value
        self.belief = Belief()
        self.odom = self.scan = None
        self.odom_arrived = self.scan_arrived = 0.0
        self.goal = self.pending = self.target = self.last_observation = None
        self.rejected = []
        self.visited = []
        self.finished = False
        self.goal_deadline = 0.0
        self.settled_after = time.monotonic() + 0.4
        self.path = Path()
        self.path.header.frame_id = 'odom'

        self.create_subscription(Odometry, '/odom', self.receive_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.receive_scan, qos_profile_sensor_data)
        self.command = self.create_publisher(Twist, '/cmd_vel', 10)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid_pub = self.create_publisher(OccupancyGrid, '/search/belief', durable)
        self.heatmap_pub = self.create_publisher(Marker, '/search/belief_cells', durable)
        self.path_pub = self.create_publisher(Path, '/search/trajectory', durable)
        self.goal_pub = self.create_publisher(Marker, '/search/viewpoint', durable)
        self.target_pub = self.create_publisher(Marker, '/search/detection', durable)
        self.create_timer(0.10, self.tick)

    def receive_odom(self, message):
        self.odom = message
        self.odom_arrived = time.monotonic()

    def receive_scan(self, message):
        self.scan = message
        self.scan_arrived = time.monotonic()

    def drive(self, linear=0.0, angular=0.0):
        command = Twist()
        command.linear.x = float(linear)
        command.angular.z = float(angular)
        self.command.publish(command)

    def tick(self):
        now = time.monotonic()
        if self.finished:
            return
        if (self.scan is None or self.odom is None
                or now - min(self.scan_arrived, self.odom_arrived) > 0.8):
            self.drive()
            return
        scan_time = self.scan.header.stamp.sec + self.scan.header.stamp.nanosec * 1e-9
        odom_time = self.odom.header.stamp.sec + self.odom.header.stamp.nanosec * 1e-9
        if abs(scan_time - odom_time) > 0.25:
            self.drive()
            return

        pose = self.odom.pose.pose
        position = np.array([pose.position.x, pose.position.y])
        q = pose.orientation
        heading = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        scan = Scan(self.scan.angle_min, self.scan.angle_increment,
                    np.asarray(self.scan.ranges), self.scan.range_min, self.scan.range_max)
        self.record_pose()
        if self.goal is not None:
            self.navigate(position, heading, scan, now)
            return
        self.drive()
        velocity = self.odom.twist.twist
        if (now < self.settled_after or abs(velocity.linear.x) > 0.025
                or abs(velocity.angular.z) > 0.05
                or self.scan.header.stamp == self.last_observation):
            return
        self.last_observation = self.scan.header.stamp
        self.observe(position, heading, scan, now)

    def navigate(self, position, heading, scan, now):
        relative = self.goal - position
        distance = np.linalg.norm(relative)
        if distance < 0.09:
            self.get_logger().info(f'Viewpoint reached at ({position[0]:.3f}, {position[1]:.3f})')
            self.rejected.append(self.goal)
            self.clear_goal(now)
            return
        bearing_error = wrap(math.atan2(relative[1], relative[0]) - heading)
        probe = rotate(relative * min(1.0, 0.45 / distance), -heading)
        if (now > self.goal_deadline or not scan.route_clear(probe, clearance=0.33)):
            self.get_logger().warning('Viewpoint abandoned because clearance or timeout failed')
            self.rejected.append(self.goal)
            self.clear_goal(now)
            marker = self.marker((0, 0), True)
            marker.action = Marker.DELETE
            self.goal_pub.publish(marker)
            return
        angular = np.clip(2.0 * bearing_error, -0.9, 0.9)
        linear = min(0.30, 1.1 * distance) if abs(bearing_error) < 0.22 else 0.0
        self.drive(linear, angular)

    def clear_goal(self, now):
        self.drive()
        self.goal = None
        self.settled_after = now + 0.45

    def observe(self, position, heading, scan, now):
        candidates = [position + rotate(center, heading)
                      for center in scan.target_candidates()]
        if candidates:
            candidate = min(candidates, key=lambda item: np.linalg.norm(item - position))
            if self.pending is None or np.linalg.norm(candidate - self.pending) > 0.075:
                self.pending = candidate
                self.settled_after = now + 0.15
                return
            self.target = (candidate + self.pending) / 2
            self.belief.update(position, heading, scan, self.target)
            self.publish_grid()
            self.target_pub.publish(self.marker(self.target, False))
            self.finish(f'Target detected at ({self.target[0]:.3f}, {self.target[1]:.3f}) '
                        f'after {len(self.visited)} viewpoint moves')
            return
        self.pending = None
        if not self.visited or np.linalg.norm(position - self.visited[-1]) > 0.2:
            self.visited.append(position)
            self.belief.update(position, heading, scan)
            self.publish_grid()
            self.get_logger().info(
                f'Observed ({position[0]:.3f}, {position[1]:.3f}): no target')
        if len(self.visited) > self.maximum or len(self.rejected) >= 2 * self.maximum:
            self.finish('Search exhausted its viewpoint budget')
            return
        choice = self.belief.select(position, heading, scan, self.visited + self.rejected)
        if choice is None:
            self.finish('Search exhausted its reachable viewpoints')
            return
        utility, probability, self.goal = choice
        self.goal_deadline = now + 25
        self.goal_pub.publish(self.marker(self.goal, True))
        self.get_logger().info(f'Selected ({self.goal[0]:.3f}, {self.goal[1]:.3f}), '
                               f'expected detection {probability:.3f}, utility {utility:.3f}')

    def finish(self, message):
        self.drive()
        self.finished = True
        self.get_logger().info(message)

    def record_pose(self):
        pose = self.odom.pose.pose
        if self.path.poses:
            last = self.path.poses[-1].pose.position
            if math.hypot(pose.position.x - last.x, pose.position.y - last.y) < 0.035:
                return
        entry = PoseStamped()
        entry.header.frame_id = 'odom'
        entry.header.stamp = self.odom.header.stamp
        entry.pose = pose
        self.path.poses.append(entry)
        self.path.header.stamp = entry.header.stamp
        self.path_pub.publish(self.path)

    def publish_grid(self):
        grid = OccupancyGrid()
        grid.header = self.path.header
        grid.info.resolution = self.belief.resolution
        grid.info.width = self.belief.width
        grid.info.height = self.belief.height
        grid.info.origin.position.x, grid.info.origin.position.y = map(float, self.belief.origin)
        grid.info.origin.orientation.w = 1.0
        relative = self.belief.mass / self.belief.mass.max()
        grid.data = np.rint(relative * 100).astype(int).tolist()
        self.grid_pub.publish(grid)

        # RViz's indexed map shader fails on some Mesa D3D12 configurations.
        cells = Marker()
        cells.header.frame_id = 'odom'
        cells.ns = 'belief'
        cells.type = Marker.CUBE_LIST
        cells.pose.orientation.w = 1.0
        cells.scale.x = cells.scale.y = self.belief.resolution * 0.93
        cells.scale.z = 0.012
        cells.color.a = 0.65
        for (x, y), score in zip(self.belief.cells, relative):
            cells.points.append(Point(x=float(x), y=float(y), z=-0.02))
            cells.colors.append(self.heatmap_color(float(score)))
        self.heatmap_pub.publish(cells)

    def heatmap_color(self, score):
        return ColorRGBA(r=0.15 + 0.85 * score, g=0.12 + 0.45 * score,
                         b=0.31 - 0.12 * score, a=1.0)

    def marker(self, point, goal):
        marker = Marker()
        marker.header.frame_id = 'odom'
        marker.ns = 'viewpoint' if goal else 'detection'
        marker.type = Marker.SPHERE if goal else Marker.CYLINDER
        marker.pose.position.x, marker.pose.position.y = map(float, point)
        marker.pose.position.z = 0.17
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = 0.25 if goal else 0.18
        marker.scale.z = 0.25 if goal else 0.34
        marker.color.r, marker.color.g, marker.color.b = (
            (1.0, 0.72, 0.10) if goal else (1.0, 0.22, 0.52))
        marker.color.a = 1.0
        return marker


def run(node_type):
    # Own shutdown so the stop can be sent while the ROS context still exists.
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = node_type()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.drive()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    run(SearchNode)
