"""Isolated no-target validation of single-frame rejection and failed verification."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from builtin_interfaces.msg import Time
from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String, UInt64

from run_phase4c import launch_trial


def check(output):
    rclpy.init()
    node = rclpy.create_node('opportunity_development_injector')
    clock, active = [None], {}
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Clock, '/clock', lambda msg: clock.__setitem__(0, msg.clock),
                             qos_profile_sensor_data)
    node.create_subscription(String, '/active_search/status',
                             lambda msg: active.update(json.loads(msg.data)), durable)
    statuses = node.create_publisher(String, '/target/status', 10)
    positions = node.create_publisher(PointStamped, '/target/position', 10)
    cancel_goal = node.create_publisher(UInt64, '/navigation/cancel_goal', 10)
    path = output / 'decisions.jsonl'
    injected = []

    def wait(predicate, seconds):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(dict(active))
            rclpy.spin_once(node, timeout_sec=.05)

    def rows():
        return [json.loads(line) for line in path.read_text().splitlines(keepends=True)
                if line.endswith('\n')]

    def inject():
        source = clock[0]
        value = source.sec * 1_000_000_000 + source.nanosec - 160_000_000
        sec, nanosec = divmod(value, 1_000_000_000)
        stamp = Time(sec=sec, nanosec=nanosec)
        point = PointStamped()
        point.header.frame_id, point.header.stamp = 'odom', stamp
        point.point.x, point.point.y, point.point.z = 1., .65, .1
        positions.publish(point)
        payload = dict(state='detected', confidence=.9, stamp=dict(sec=stamp.sec, nanosec=stamp.nanosec))
        statuses.publish(String(data=json.dumps(payload)))
        injected.append(stamp.sec + stamp.nanosec / 1e9)

    try:
        wait(lambda: clock[0] is not None and active.get('state') == 'navigation', 30)
        # Allow the goal to be acknowledged, then publish exactly one false positive.
        until = time.monotonic() + .6
        wait(lambda: time.monotonic() >= until, 2)
        inject()
        until = time.monotonic() + 1.1
        wait(lambda: time.monotonic() >= until, 2)
        assert active['state'] == 'navigation'
        assert not any(row['kind'] == 'navigation_interruption' for row in rows())
        # Now challenge post-cancel verification with multiple credible synthetic hits.
        for _ in range(6):
            if active.get('state') != 'navigation':
                break
            inject()
            until = time.monotonic() + .14
            wait(lambda: time.monotonic() >= until, 2)
        wait(lambda: any(row['kind'] == 'opportunity_recovery' for row in rows()), 15)
        wait(lambda: active.get('state') == 'navigation' and active.get('attempts') == 3, 15)
        old_goal = next(row['goal_id'] for row in rows() if row['kind'] == 'navigation_interruption')
        until = time.monotonic() + .5
        wait(lambda: time.monotonic() >= until, 2)
        cancel_goal.publish(UInt64(data=old_goal))
        wait(lambda: active.get('state') == 'finished', 90)
        trace = rows()
        assert sum(row['kind'] == 'navigation_interruption' for row in trace) == 1
        assert active['outcome'] != 'target_confirmed'
        assert any(row['kind'] == 'result' and row['decision'] == 3
                   and row['navigation'] == 'succeeded' for row in trace)
        (output/'control.json').write_text(json.dumps(dict(injected_s=injected, delayed_cancel_goal_id=old_goal, final=active), indent=2))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--launch', action='store_true')
    parser.add_argument('--domain', type=int, default=134)
    args = parser.parse_args()
    if not args.launch:
        check(args.output)
        sys.exit(0)
    root = args.output.resolve()
    root.mkdir(parents=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), GZ_PARTITION=f'opportunity_control_{os.getpid()}')
    command = ['ros2', 'launch', 'perception_sim', 'residential_active_search.launch.py',
               'environment:=b14', 'target:=none', 'max_views:=3', 'sim_seconds:=90.0',
               'travel_weight:=0.0008', 'live_navigation:=true', 'opportunistic_detection:=true',
               'gui:=false', 'rviz:=false', f'decision_log:={root / "decisions.jsonl"}']
    with (root/'launch.log').open('x') as log, launch_trial(command, log):
        subprocess.run([sys.executable, __file__, str(root)], stdout=log, stderr=log, check=True)
