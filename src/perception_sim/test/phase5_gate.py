"""Evaluation-only Gazebo fixture that blocks live reachability near the initial rover."""
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.pose_v_pb2 import Pose_V
from gz.msgs10.entity_pb2 import Entity
from gz.transport13 import Node as GazeboNode
import rclpy

from check_active_search import start_trial


class Gate:
    NAME = 'phase5_near_gate'

    def __init__(self, node, temporary, deadline, delayed=False, near_observation=False, trapped=False, adaptive=False, complete=False, remove_on_brake=False):
        self.adaptive = adaptive
        self.removal_event = 'stop_requested' if remove_on_brake else 'actual_stop'
        self.delayed = delayed or near_observation or adaptive
        self.near_observation = near_observation
        self.deadline = deadline
        self.temporary = temporary
        self.gz = GazeboNode()
        self.pose_topic = '/world/residential/pose/info'
        self.pose_seen = False
        self.pose_batches = 0
        self.gz.subscribe(Pose_V, self.pose_topic, self.receive_poses)
        self.removed = False
        if complete:
            dimensions = ('-4.225 2.025 .31', '.55 .42 .62')
        elif adaptive:
            dimensions = ('-3.5 .925 .31', '1.05 .45 .62')
        elif trapped:
            dimensions = ('-.54 0 .25', '.23 .47 .50')
        elif near_observation:
            dimensions = ('-.78 .10 .25', '.23 .47 .50')
        elif delayed:
            dimensions = ('-3.5 0.925 0.31', '1.05 .45 .62')
        else:
            dimensions = ('0.55 0.01 0.25', '.18 .49 .50')
        center, size = dimensions
        self.model = EntityFactory(sdf=f'''<sdf version="1.9"><model name="{self.NAME}">
          <static>true</static><pose>{center} 0 0 0</pose><link name="body">
          <collision name="box"><geometry><box><size>{size}</size></box></geometry></collision>
          <visual name="visual"><geometry><box><size>{size}</size></box></geometry></visual>
          </link></model></sdf>''')
        self.spawned = False
        if self.delayed:
            start_trial(node)
            return
        self.spawn()
        settle = time.monotonic() + 4.
        while time.monotonic() < settle:
            rclpy.spin_once(node, timeout_sec=.1)
        start_trial(node)

    def receive_poses(self, message):
        self.pose_batches += 1
        self.pose_seen = any(pose.name == self.NAME for pose in message.pose)

    def spawn(self):
        spawn_deadline = min(self.deadline, time.monotonic() + 30.)
        while time.monotonic() < spawn_deadline:
            ok, result = self.gz.request('/world/residential/create', self.model, EntityFactory, Boolean, 1200)
            if ok and result.data:
                break
            # A request can create the entity even if its response arrives after a timeout.
            time.sleep(.2)
            if self.pose_seen:
                break
        else:
            raise RuntimeError('Could not spawn evaluation gate')
        self.spawned = True

    def update(self, rows, navigation=()):
        if self.delayed and not self.spawned and (not self.adaptive or any(
            event['event'] == 'path_dispatched' for event in navigation)) and any(
            row['kind'] == 'decision' and (row.get('selected_id') is not None or self.near_observation)
            for row in rows
        ):
            self.spawn()
        if self.temporary and not self.removed and (any(
            event['event'] == self.removal_event for event in navigation) if self.adaptive else any(
            (row['kind'] == 'result' and row.get('navigation') == 'failed')
            if self.delayed else row['kind'] == 'no_candidate' for row in rows
        )):
            entity = Entity(name=self.NAME, type=Entity.MODEL)
            ok, result = self.gz.request('/world/residential/remove', entity, Entity, Boolean, 1000)
            if not (ok and result.data):
                batches = self.pose_batches
                time.sleep(.25)
                if self.pose_batches <= batches or self.pose_seen:
                    raise RuntimeError('Could not remove evaluation gate')
            self.removed = True
