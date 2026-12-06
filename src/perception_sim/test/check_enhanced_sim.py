"""Sample the live enhanced apartment, with optional motion in the empty-target scene."""
import argparse
from collections import Counter, deque
import json
import math
import time
import xml.etree.ElementTree as ET

from geometry_msgs.msg import PointStamped, Twist
from nav_msgs.msg import Odometry
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker

from audit_enhanced_layout import PACKAGE, box_bounds


def stamp(message):
    t = message.header.stamp
    return t.sec + t.nanosec / 1e9


def yaw(message):
    q = message.pose.pose.orientation
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class Audit:
    def __init__(self, node):
        self.node = node
        self.data = {}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)
        for name, topic, kind in [
            ('rgb', '/rgbd/image', Image), ('depth', '/rgbd/depth_image', Image),
            ('info', '/rgbd/camera_info', CameraInfo), ('scan', '/scan', LaserScan),
            ('clock', '/clock', Clock), ('odom', '/odom', Odometry),
            ('annotated', '/target/annotated', Image), ('status', '/target/status', String),
            ('position', '/target/position', PointStamped), ('marker', '/target/marker', Marker),
        ]:
            queue = self.data[name] = deque(maxlen=6500 if name == "clock" else 500)
            qos = 10 if name in ('status', 'position', 'marker') else qos_profile_sensor_data
            node.create_subscription(kind, topic, lambda msg, q=queue: q.append((time.monotonic(), msg)), qos)
        self.commands = node.create_publisher(Twist, '/cmd_vel', 10)

    def latest(self, name):
        return self.data[name][-1][1]

    def spin(self, interval):
        end = time.monotonic() + interval
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.025)

    def sample(self, seconds, expected):
        names = ('rgb', 'depth', 'info', 'scan', 'clock', 'odom', 'annotated', 'status')
        deadline = time.monotonic() + 30
        while min(len(self.data[n]) for n in names) < 6 and time.monotonic() < deadline:
            self.spin(.2)
        assert min(len(self.data[n]) for n in names) >= 6
        start = time.monotonic()
        self.spin(seconds)
        elapsed = time.monotonic() - start
        samples = {name: [msg for t, msg in self.data[name] if t >= start] for name in self.data}
        assert all(len(samples[n]) >= 6 for n in names)
        for name in ('rgb', 'depth', 'info'):
            assert all((m.width, m.height, m.header.frame_id) == (320, 240, 'rgbd_optical_frame')
                       for m in samples[name])
        assert all(m.encoding == 'rgb8' for m in samples['rgb'])
        assert all(m.encoding == '32FC1' for m in samples['depth'])
        assert all(m.k[0] > 0 for m in samples['info'])
        depth = np.frombuffer(samples['depth'][-1].data, dtype='<f4')
        assert np.isfinite(depth).sum() > 100
        assert all(len(m.ranges) == 360 and m.header.frame_id == 'lidar_link'
                   and np.isfinite(m.ranges).sum() > 200 for m in samples['scan'])
        matched = set.intersection(*({stamp(m) for m in samples[n]} for n in ('rgb', 'depth', 'info')))
        assert len(matched) >= 6
        for name in ('scan', 'odom', 'rgb', 'depth'):
            assert stamp(samples[name][-1]) > stamp(samples[name][0])

        transform = self.tf.lookup_transform(
            'base_link', 'rgbd_optical_frame', Time())
        t = transform.transform.translation
        assert math.isclose(t.x, .18, abs_tol=.0001) and math.isclose(t.z, .26, abs_tol=.0001)
        self.tf.lookup_transform('odom', 'rgbd_optical_frame',
                                 Time.from_msg(samples['odom'][-2].header.stamp))
        self.tf.lookup_transform('base_link', 'lidar_link', Time())
        statuses = [json.loads(m.data) for m in samples['status']]
        counts = Counter(m['state'] for m in statuses)
        adds = sum(m.action == Marker.ADD for m in samples['marker'])
        print(f'{elapsed:.2f}s RTF={(self.clock(samples["clock"][-1])-self.clock(samples["clock"][0]))/elapsed:.3f} '
              + ' '.join(f'{name}={len(samples[name])/elapsed:.2f}Hz' for name in names if name != 'clock'),
              flush=True)
        print(f'{len(matched)} aligned RGB-D/calibration captures, states={dict(counts)}, '
              f'positions={len(samples["position"])}, marker adds={adds}', flush=True)
        if expected == 'detected':
            assert counts['detected'] >= .90*len(statuses) and adds
            assert all(m.header.frame_id == 'odom' for m in samples['position'])
            valid = [m for m in statuses if m['state'] == 'detected']
            confidence = [m['confidence'] for m in valid]
            point = samples['position'][-1].point
            print(f'confidence median={np.median(confidence):.3f}, '
                  f'last position=({point.x:.3f}, {point.y:.3f}, {point.z:.3f})', flush=True)
        if expected == 'negative':
            assert counts == {'negative': len(statuses)} and not samples['position'] and not adds

    def compare_spawn_geometry(self):
        """Compare sampled live rays to the simplified Phase 3.5 collision geometry."""
        root = ET.parse(PACKAGE/'worlds/enhanced_residential.sdf')
        boxes = [bound for model in root.findall('./world/model')
                 if model.get('name') != 'rover' for bound in box_bounds(model)]

        def ranges(origin, directions):
            result = np.full(len(directions), np.inf)
            for _, low, high in boxes:
                parallel = abs(directions) < 1e-9
                with np.errstate(divide='ignore', invalid='ignore'):
                    a = (low-origin)/directions
                    b = (high-origin)/directions
                near = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1)
                far = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1)
                outside = np.any(parallel & ((origin < low) | (origin > high)), axis=1)
                hit = (near > 0) & (near <= far) & ~outside
                result[hit] = np.minimum(result[hit], near[hit])
            return result

        def report(label, predicted, measured):
            finite = np.isfinite(predicted) & np.isfinite(measured)
            e = abs(measured[finite] - predicted[finite])
            print(f'{label} collision comparison: {len(e)} rays, '
                  f'median error={np.median(e):.3f} m, within 6 cm={np.sum(e < .06)}', flush=True)

        scan = self.latest('scan')
        angles = scan.angle_min + np.arange(len(scan.ranges))*scan.angle_increment
        horizontal = np.column_stack((np.cos(angles), np.sin(angles), np.zeros(len(angles))))
        report('LiDAR', ranges(np.array([0, 0, .30]), horizontal), np.array(scan.ranges))

        depth, info = self.latest('depth'), self.latest('info')
        v, u = np.mgrid[4:depth.height:10, 4:depth.width:10]
        right = (u.ravel()+.5-info.k[2])/info.k[0]
        down = (v.ravel()+.5-info.k[5])/info.k[4]
        c, s = math.cos(math.radians(10)), math.sin(math.radians(10))
        directions = np.column_stack((c-s*down, -right, -s-c*down))
        image = np.ndarray((depth.height,depth.width), dtype='<f4', buffer=depth.data,
                           strides=(depth.step,4))
        report('RGB-D', ranges(np.array([.18, 0, .40]), directions), image[v,u].ravel())

    @staticmethod
    def clock(message):
        return message.clock.sec + message.clock.nanosec/1e9

    def drive(self, goal, forward):
        deadline = time.monotonic() + 45
        moved = False
        try:
            while time.monotonic() < deadline:
                odom = self.latest('odom')
                assert time.monotonic() - self.data['odom'][-1][0] < .75, 'Stale odometry'
                p = odom.pose.pose.position
                angle = yaw(odom)
                if forward:
                    dx, dy = goal[0]-p.x, goal[1]-p.y
                    if math.hypot(dx, dy) < .075:
                        moved = True
                        break
                    bearing = math.atan2(dy, dx)
                else:
                    bearing = goal
                error = math.atan2(math.sin(bearing-angle), math.cos(bearing-angle))
                if not forward and abs(error) < .025:
                    moved = True
                    break
                command = Twist()
                command.angular.z = float(np.clip(1.9*error, -.48, .48))
                if forward and abs(error) < .22:
                    command.linear.x = min(.20, .75*math.hypot(dx,dy))
                self.commands.publish(command)
                self.spin(.08)
        finally:
            for _ in range(7):
                self.commands.publish(Twist())
                self.spin(.12)
        assert moved, (goal, p.x, p.y, angle)
        odom = self.latest('odom')
        p = odom.pose.pose.position
        twist = odom.twist.twist
        print(f'goal={goal}: stopped x={p.x:.3f} y={p.y:.3f} yaw={yaw(odom):.3f}, '
              f'linear={twist.linear.x:.3f} angular={twist.angular.z:.3f}', flush=True)
        assert abs(twist.linear.x) < .025 and abs(twist.angular.z) < .05


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('expect', choices=('detected', 'negative', 'observe'))
    parser.add_argument('--seconds', type=float, default=8)
    parser.add_argument('--compare-spawn-geometry', action='store_true',
                        help='Compare live rays against colliders at start:=default')
    parser.add_argument('--drive-empty-scene', action='store_true',
                        help='Use only with target:=none, start:=default')
    parser.add_argument('--drive-kitchen-pass', action='store_true',
                        help='Use only with target:=none, start:=kitchen_view')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('enhanced_sim_audit')
    try:
        audit = Audit(node)
        audit.sample(args.seconds, args.expect)
        if args.compare_spawn_geometry or args.drive_empty_scene:
            audit.compare_spawn_geometry()
        if args.drive_empty_scene:
            audit.drive((2.15, 0), forward=True)
            audit.drive(math.pi/2, forward=False)
            audit.drive((2.15, 1.82), forward=True)
            audit.sample(4, 'negative')
        if args.drive_kitchen_pass:
            audit.drive((1.82, 0), forward=True)
            audit.sample(4, 'negative')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
