"""Presentation-only SDF styling pacing."""
import json
import math
import time

from geometry_msgs.msg import Point
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker

from .node import SearchNode


class DemoSearchNode(SearchNode):
    def __init__(self):
        super().__init__()
        self.declare_parameter('demo_speed', 0.55)
        self.declare_parameter('demo_hold', 1.5)
        self.speed = self.get_parameter('demo_speed').value
        self.hold = self.get_parameter('demo_hold').value
        self.started = self.finished_at = None
        self.departure = 0.0
        self.viewpoints = 0
        self.result = 'Awaiting start'
        self.create_service(Trigger, '/search/start', self.start)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/search/demo_status', durable)
        self.rays_pub = self.create_publisher(Marker, '/search/scan_rays', 1)
        self.create_timer(0.20, self.publish_presentation)

    def start(self, _request, response):
        if self.started is not None:
            response.message = 'Restart the presentation for a fresh trial.'
            return response
        if self.scan is None or self.odom is None:
            response.message = 'Waiting for the Gazebo scan and odometry.'
            return response
        self.started = time.monotonic()
        self.settled_after = self.started + self.hold
        self.result = 'No detection yet'
        response.success = True
        response.message = 'Search started.'
        self.get_logger().info(response.message)
        return response

    def tick(self):
        if self.started is None or time.monotonic() < self.departure:
            self.drive()
            return
        super().tick()

    def drive(self, linear=0.0, angular=0.0):
        super().drive(linear * self.speed, angular * self.speed)

    def observe(self, position, heading, scan, now):
        super().observe(position, heading, scan, now)
        if self.goal is not None:
            self.departure = now + self.hold
            self.goal_deadline = self.departure + 25 / self.speed

    def clear_goal(self, now):
        super().clear_goal(now)
        self.settled_after = now + self.hold

    def navigate(self, position, heading, scan, now):
        if math.dist(self.goal, position) < 0.09:
            self.viewpoints += 1
        super().navigate(position, heading, scan, now)

    def finish(self, message):
        super().finish(message)
        self.finished_at = time.monotonic()
        self.result = message

    def heatmap_color(self, score):
        return ColorRGBA(r=0.055 + 0.945 * score**0.80,
                         g=0.10 + 0.76 * score**1.7,
                         b=0.20 + 0.40 * score * (1 - score), a=1.0)

    def publish_presentation(self):
        now = time.monotonic()
        ready = (self.scan is not None and self.odom is not None
                 and now - min(self.scan_arrived, self.odom_arrived) < 0.8)
        if self.started is None:
            state = 'Ready to start' if ready else 'Waiting for simulator'
        elif self.finished:
            state = 'Target detected' if self.target is not None else 'Search complete'
        elif not ready:
            state = 'Waiting for fresh LiDAR and odometry'
        elif self.goal is None:
            state = 'Observing and updating belief'
        elif now < self.departure:
            state = 'Viewpoint selected'
        else:
            state = 'Driving to viewpoint'
        elapsed = (self.finished_at or now) - self.started if self.started is not None else 0
        self.status_pub.publish(String(data=json.dumps({
            'state': state, 'elapsed': elapsed, 'viewpoints': self.viewpoints,
            'result': self.result, 'ready': ready and self.started is None,
        })))
        self.publish_rays(now)

    def publish_rays(self, now):
        if self.scan is None or now - self.scan_arrived > 0.8:
            return
        scan = self.scan
        rays = Marker()
        rays.header = scan.header
        rays.ns = 'measured_lidar_rays'
        rays.type = Marker.LINE_LIST
        rays.pose.orientation.w = 1.0
        rays.scale.x = 0.013
        rays.color = ColorRGBA(r=0.16, g=0.77, b=1.0, a=0.50)
        rays.lifetime.nanosec = 500_000_000
        for index in range(0, len(scan.ranges), 5):
            distance = scan.ranges[index]
            if math.isfinite(distance) and scan.range_min <= distance < scan.range_max:
                angle = scan.angle_min + index * scan.angle_increment
                rays.points.extend((Point(), Point(x=distance * math.cos(angle),
                                                    y=distance * math.sin(angle))))
        self.rays_pub.publish(rays)


def main():
    from .node import run
    run(DemoSearchNode)
