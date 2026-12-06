"""Evaluation-only Gazebo contacts and ROS motion telemetry."""
import json
import time

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from gz.msgs10.contacts_pb2 import Contacts
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.transport13 import SubscribeOptions


def seconds(stamp):
    return stamp.sec + (stamp.nanosec if hasattr(stamp, 'nanosec') else stamp.nsec) / 1e9


class SafetyTrace:
    def __init__(self, node, gz):
        self.clock = 0.
        self.commands, self.odometry, self.truth, self.contacts = [], [], [], []
        self.contact_messages = {}
        self.fixture_presence = []
        self.gz = gz
        node.create_subscription(Clock, '/clock', self.receive_clock, qos_profile_sensor_data)
        node.create_subscription(Twist, '/cmd_vel', lambda msg: self.commands.append(
            [self.clock, time.monotonic(), msg.linear.x, msg.angular.z]), 30)
        node.create_subscription(Odometry, '/odom', lambda msg: self.odometry.append(
            [seconds(msg.header.stamp), time.monotonic(), msg.twist.twist.linear.x,
             msg.twist.twist.angular.z]), 50)
        self.pose_topic = '/world/residential/pose/info'
        assert gz.subscribe(Pose_V, self.pose_topic, self.receive_truth)
        self.topics = []
        for link, collider in (('base_link', 'chassis'), ('base_link', 'rear_ball'),
                               ('left_wheel', 'collision'), ('right_wheel', 'collision')):
            topic = f'/world/residential/model/rover/link/{link}/sensor/audit_{link}_{collider}/contact'
            assert gz.subscribe_raw(topic, self.monitor(topic), Contacts.DESCRIPTOR.full_name, SubscribeOptions())
            self.topics.append(topic)

    def receive_clock(self, msg):
        self.clock = seconds(msg.clock)

    def receive_truth(self, msg):
        stamp = seconds(msg.header.stamp)
        fixtures = set()
        rover = None
        for pose in msg.pose:
            if pose.name == 'rover':
                rover = pose
            elif pose.name.startswith('history_carton') or pose.name == 'phase5_near_gate':
                fixtures.add(pose.name)
        if rover is not None:
            self.truth.append([stamp, rover.position.x, rover.position.y])
            self.fixture_presence.append([stamp, sorted(fixtures)])

    def monitor(self, topic):
        def receive(data, _):
            self.contact_messages[topic] = self.contact_messages.get(topic, 0) + 1
            if b'history_carton' not in data and b'phase5_near_gate' not in data:
                return
            msg = Contacts.FromString(data)
            for event in msg.contact:
                names = sorted((event.collision1.name, event.collision2.name))
                if any('history_carton' in name or 'phase5_near_gate' in name for name in names):
                    self.contacts.append([seconds(msg.header.stamp), *names])
        return receive

    def write(self, output):
        for topic in [self.pose_topic, *self.topics]:
            self.gz.unsubscribe(topic)
        data = dict(commands=self.commands, odometry=self.odometry, truth=self.truth,
                    fixture_contacts=self.contacts, contact_messages=self.contact_messages,
                    fixture_presence=self.fixture_presence)
        output.write_text(json.dumps(data))
