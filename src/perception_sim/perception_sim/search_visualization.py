"""Lightweight markers for the active-search development view."""
import math

from geometry_msgs.msg import Point
import numpy as np
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray


def point(xyz):
    return Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2]))


def marker(name, kind, frame='map'):
    msg = Marker()
    msg.header.frame_id = frame
    msg.ns = name
    msg.type = kind
    msg.action = Marker.ADD
    msg.pose.orientation.w = 1.
    return msg


class SearchMarkers:
    def __init__(self, node, scene, optical_frame):
        self.scene = scene
        self.original_published = False
        self.optical_frame = optical_frame
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.belief = node.create_publisher(MarkerArray, '/active_search/belief', qos)
        self.covered = node.create_publisher(Marker, '/active_search/covered', qos)
        self.candidates = node.create_publisher(Marker, '/active_search/candidates', qos)
        self.selected = node.create_publisher(Marker, '/active_search/selected', qos)
        self.original = node.create_publisher(Marker, '/active_search/original_viewpoint', qos)
        self.rejected = node.create_publisher(Marker, '/active_search/rejected_viewpoint', qos)
        self.status = node.create_publisher(Marker, '/active_search/planning_status', qos)
        self.frustum = node.create_publisher(Marker, '/active_search/camera_fov', qos)
        self.target = node.create_publisher(Marker, '/active_search/confirmed_position', qos)

    def publish_belief(self, mass):
        peak = max(mass[:-1].max(), 1e-9)
        floor = marker('Floor support', Marker.CUBE_LIST)
        elevated = marker('Elevated supports', Marker.CUBE_LIST)
        for msg, width in [(floor, .21), (elevated, .135)]:
            msg.scale.x = msg.scale.y = width
            msg.scale.z = .012
            msg.color.a = .62
        for xyz, layer, probability in zip(self.scene.hypotheses, self.scene.layer, mass):
            score = math.sqrt(probability / peak)
            flat = layer == 'floor'
            msg = floor if flat else elevated
            msg.points.append(point((xyz[0], xyz[1], xyz[2] - self.scene.base_height)))
            msg.colors.append(ColorRGBA(
                r=float(.18 + .82 * score) if flat else .73,
                g=float(.26 + .58 * score) if flat else .39,
                b=.10 if flat else 1.,
                a=float(.12 + .50 * score)))
        self.belief.publish(MarkerArray(markers=[floor, elevated]))

    def publish_coverage(self, tested):
        msg = marker('Support tested by a valid negative', Marker.SPHERE_LIST)
        msg.scale.x = msg.scale.y = msg.scale.z = .032
        msg.color = ColorRGBA(r=.12, g=.84, b=.74, a=.86)
        for x, y, z in self.scene.hypotheses[tested[:-1]]:
            msg.points.append(point((x, y, z - self.scene.base_height + .020)))
        self.covered.publish(msg)

    def publish_candidates(self, poses):
        msg = marker('Reachable headings', Marker.LINE_LIST)
        msg.scale.x = .012
        msg.color = ColorRGBA(r=.20, g=.87, b=1., a=.34)
        for x, y, yaw in poses:
            msg.points.extend([point((x, y, -.025)),
                               point((x + .22 * math.cos(yaw), y + .22 * math.sin(yaw), -.025))])
        self.candidates.publish(msg)

    def viewpoint_arrow(self, pose):
        msg = marker('Selected observation pose', Marker.ARROW)
        x, y, yaw = pose
        msg.pose.position = point((x, y, .10))
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msg.scale.x, msg.scale.y, msg.scale.z = .48, .11, .11
        msg.color = ColorRGBA(r=1., g=.39, b=.10, a=.98)
        return msg

    def publish_original(self, pose):
        self.original.publish(self.viewpoint_arrow(pose))
        self.original_published = True

    def publish_selected(self, pose):
        if not self.original_published:
            self.publish_original(pose)
        msg = self.viewpoint_arrow(pose)
        msg.color = ColorRGBA(r=.30, g=1., b=.34, a=.98)
        self.selected.publish(msg)

    def publish_rejected(self, pose):
        msg = marker('Rejected viewpoint', Marker.SPHERE)
        msg.pose.position = point((*pose[:2], .20))
        msg.scale.x = msg.scale.y = msg.scale.z = .29
        msg.color = ColorRGBA(r=1., g=.12, b=.12, a=.96)
        self.rejected.publish(msg)

    def planning_status(self, text):
        msg = planning_text(text)
        msg.pose.position.z = .90
        msg.lifetime.sec = 5
        self.status.publish(msg)

    def publish_frustum(self, camera):
        msg = marker('Camera field of view', Marker.LINE_LIST, self.optical_frame)
        msg.scale.x = .012
        msg.frame_locked = True
        msg.color = ColorRGBA(r=.36, g=.69, b=1., a=.53)
        extent = .85
        vertices = [point(((u - camera.cx) * extent / camera.fx,
                           (v - camera.cy) * extent / camera.fy, extent))
                    for u, v in [(0, 0), (camera.width, 0),
                                 (camera.width, camera.height), (0, camera.height)]]
        for a, b in zip(vertices, vertices[1:] + vertices[:1]):
            msg.points.extend([Point(), a, a, b])
        self.frustum.publish(msg)

    def publish_target(self, position):
        msg = marker('Confirmed remote surface', Marker.SPHERE)
        msg.pose.position = point(position - np.array((0., 0., self.scene.base_height)))
        msg.scale.x = msg.scale.y = msg.scale.z = .18
        msg.color = ColorRGBA(r=1., g=.15, b=.64, a=.95)
        self.target.publish(msg)


class AdaptiveMarkers:
    def __init__(self, node):
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.old_path = node.create_publisher(Marker, '/navigation/original_path', qos)
        self.updated_path = node.create_publisher(Marker, '/navigation/updated_path', qos)
        self.history_pub = node.create_publisher(MarkerArray, '/navigation/replan_history', qos)
        self.hits = node.create_publisher(Marker, '/navigation/unexpected_obstacles', qos)
        self.status_pub = node.create_publisher(Marker, '/navigation/planning_status', qos)
        self.limit = node.declare_parameter('visible_replan_history', 5).value
        if self.limit < 0:
            raise ValueError('visible_replan_history must be nonnegative')
        self.original = None
        self.latest = None
        self.history = []
        self.visible = set()

    @staticmethod
    def path_marker(points, name, identifier, color, width, height, dashed):
        msg = marker(name, Marker.LINE_LIST if dashed else Marker.LINE_STRIP)
        msg.id = identifier
        msg.scale.x = width
        msg.color = color
        points = np.asarray(points)
        if dashed:
            for a, b in zip(points[:-1], points[1:]):
                displacement = b - a
                length = np.linalg.norm(displacement)
                for start in np.arange(0., length, .26):
                    for distance in (start, min(start + .14, length)):
                        xy = a + distance / length * displacement
                        msg.points.append(point((*xy, height)))
        else:
            msg.points = [point((*xy, height)) for xy in points]
        return msg

    def original_path(self, points):
        if self.original is None:
            self.original = self.path_marker(points, 'Original path', 0,
                                             ColorRGBA(r=1., g=.47, b=.05, a=1.), .045, .125, True)
            self.old_path.publish(self.original)

    def replan(self, identifier, points):
        if self.latest is not None:
            self.history.append(self.latest)
        self.latest = (identifier, np.array(points, copy=True))
        self.updated_path.publish(self.path_marker(points, 'Latest replan', 0,
                                                   ColorRGBA(r=.17, g=1., b=.35, a=1.), .07, .18, False))
        shown = list(reversed(self.history[-self.limit:])) if self.limit else []
        ids = {key for key, _ in shown}
        markers = []
        for age, (key, path) in enumerate(shown):
            color = ColorRGBA(r=.70, g=.33, b=1., a=max(.16, .83 * .76**age))
            markers.append(self.path_marker(path, 'Replan history', key, color, .040, .14, True))
        for key in sorted(self.visible - ids):
            delete = marker('Replan history', Marker.LINE_LIST)
            delete.id, delete.action = key, Marker.DELETE
            markers.append(delete)
        self.visible = ids
        self.history_pub.publish(MarkerArray(markers=markers))

    def reset_paths(self):
        for publisher in (self.old_path, self.updated_path):
            msg = marker('Reset path', Marker.LINE_LIST)
            msg.action = Marker.DELETEALL
            publisher.publish(msg)
        msg = marker('Reset history', Marker.LINE_LIST)
        msg.action = Marker.DELETEALL
        self.history_pub.publish(MarkerArray(markers=[msg]))
        self.original = self.latest = None
        self.history.clear()
        self.visible.clear()

    def obstacles(self, hits):
        msg = marker('Unexpected LiDAR returns', Marker.SPHERE_LIST)
        msg.scale.x = msg.scale.y = msg.scale.z = .09
        msg.color = ColorRGBA(r=1., g=.10, b=.08, a=.96)
        msg.points = [point((x, y, .16)) for x, y in hits]
        msg.lifetime.sec = 12
        self.hits.publish(msg)

    def status(self, text):
        self.status_pub.publish(planning_text(text))


def planning_text(text):
    msg = marker('Planning status', Marker.TEXT_VIEW_FACING, 'base_link')
    msg.pose.position.z = .64
    msg.scale.z = .20
    msg.color = ColorRGBA(r=1., g=1., b=1., a=1.)
    msg.text = text
    msg.frame_locked = True
    return msg
