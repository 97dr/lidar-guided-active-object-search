"""Insert two temporary Gazebo obstacles on successive real navigation legs."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.transport13 import Node as GazeboNode
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from geometry_msgs.msg import PoseStamped

from check_navigation import goal as goal_message
from run_phase4c import launch_trial
from safety_trace import SafetyTrace


def collect(root, gui, audit=False, single=False, hold=False):
    rclpy.init()
    node = rclpy.create_node('plan_history_evaluator')
    gz = GazeboNode()
    trace = SafetyTrace(node, gz) if audit else None
    nav = {}
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/navigation/status',
                             lambda msg: nav.update(json.loads(msg.data)), durable)
    goals = node.create_publisher(PoseStamped, '/navigation/goal', 10)

    def wait(predicate, timeout):
        deadline = time.monotonic() + timeout
        while not predicate():
            if time.monotonic() >= deadline:
                raise TimeoutError(f'Navigation condition timed out: {nav}')
            rclpy.spin_once(node, timeout_sec=.05)

    def start(pose):
        wait(lambda: nav.get('ready_to_observe') and goals.get_subscription_count(), 30)
        identifier = nav['goal_id'] + 1
        goals.publish(goal_message(pose))
        wait(lambda: nav.get('goal_id') == identifier, 8)
        return identifier

    def finish(identifier, timeout):
        wait(lambda: nav.get('goal_id') == identifier and nav.get('state') in
             ('succeeded', 'failed', 'rejected', 'cancelled'), timeout)
        return dict(nav)

    events, terminal, fixture_requests = [], [], []
    node.create_subscription(String, '/navigation/adaptive_events',
                             lambda msg: events.append(json.loads(msg.data)), 20)

    def request(action, message, kind, fixture, goal_id):
        before = trace.truth[-1][0] if trace and trace.truth else (trace.clock if trace else None)
        ok, result = gz.request('/world/residential/' + action, message, kind, Boolean, 3500)
        fixture_requests.append(dict(action=action, fixture=fixture, goal_id=goal_id, before_sim_s=before,
                                     after_sim_s=trace.truth[-1][0] if trace and trace.truth else before, acknowledged=bool(ok and result.data)))

    def leg(goal, name, center):
        identifier = start(goal)
        x, y = center
        request('create', EntityFactory(sdf=f'''<sdf version="1.9"><model name="{name}">
          <static>true</static><pose>{x} {y} .30 0 0 0</pose><link name="body">
          <collision name="block"><geometry><box><size>.32 .48 .60</size></box></geometry></collision>
          <visual name="block"><geometry><box><size>.32 .48 .60</size></box></geometry></visual>
          </link></model></sdf>'''), EntityFactory, name, identifier)
        wait(lambda: any(row['goal_id'] == identifier and row['event'] == 'stop_requested'
                               for row in events), 25)
        if hold:
            wait(lambda: any(row['goal_id'] == identifier and row['event'] == 'actual_stop'
                             for row in events), 10)
        request('remove', Entity(name=name, type=Entity.MODEL), Entity, name, identifier)
        terminal.append(finish(identifier, timeout=165 if hold else 65))
        assert terminal[-1]['state'] == 'succeeded', terminal[-1]

    try:
        leg((-2.525, .325, 0.), 'history_carton_one', (-1.45, .15))
        if not single:
            leg((-.1, 0., 0.), 'history_carton_two', (-1.1, .14))
        terminal.append(finish(start((1.3, .3, 0.)), timeout=35))
        assert terminal[-1]['state'] == 'succeeded', terminal[-1]
        if single:
            (root/'verification.json').write_text(json.dumps(dict(terminals=terminal), indent=2))
            return
        # Subscribe after completion to verify that the complete marker set is durable.
        samples = {}
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for key, kind, topic in [('original', Marker, 'original_path'), ('latest', Marker, 'updated_path'),
                                 ('history', MarkerArray, 'replan_history')]:
            node.create_subscription(kind, '/navigation/' + topic,
                                     lambda msg, label=key: samples.__setitem__(label, msg), durable)
        wait(lambda: len(samples) == 3, 5)
        plans = [event for event in events if event['event'] == 'path_replanned']
        assert [plan['plan_id'] for plan in plans] == [1, 2]
        assert len(samples['original'].points) and len(samples['latest'].points)
        assert [m.id for m in samples['history'].markers if m.action == Marker.ADD] == [1]
        result = dict(terminals=terminal, historical_ids=[1], original_marker_points=len(samples['original'].points),
                      latest_marker_points=len(samples['latest'].points), latest_plan_id=2, fixture_requests=fixture_requests)
        if gui:
            display_topics = {'/navigation/original_path', '/navigation/updated_path',
                              '/navigation/replan_history', '/navigation/trajectory', '/navigation/path'}
            rviz_topics = {topic for topic in display_topics if any(
                'rviz' in endpoint.node_name for endpoint in node.get_subscriptions_info_by_topic(topic))}
            result['rviz_path_subscriptions'] = sorted(rviz_topics)
            assert {'/navigation/original_path', '/navigation/updated_path',
                    '/navigation/replan_history'}.issubset(rviz_topics), rviz_topics
            child = Path(__file__).with_name('adaptive_capture.py')
            capture = subprocess.run([sys.executable, str(child), str(root), '--suffix=-completed'], check=False)
            result['screenshot_saved'] = capture.returncode == 0
        client = node.create_client(Trigger, '/navigation/reset_plan_history')
        assert client.wait_for_service(timeout_sec=5.)
        reset = client.call_async(Trigger.Request())
        wait(reset.done, 5)
        assert reset.result().success
        wait(lambda: samples['original'].action == Marker.DELETEALL
             and samples['latest'].action == Marker.DELETEALL
             and any(m.action == Marker.DELETEALL for m in samples['history'].markers), 5)
        assert [row['plan_id'] for row in events if row['event'] == 'path_replanned'] == [1, 2]
        result['explicit_reset_cleared_all_marker_layers'] = True
        (root/'verification.json').write_text(json.dumps(result, indent=2))
    finally:
        if trace:
            trace.write(root/'safety-trace.json')
            publishers = [item.node_name for item in node.get_publishers_info_by_topic('/cmd_vel')]
            (root/'cmd-vel-publishers.json').write_text(json.dumps(publishers))
            (root/'fixture-requests.json').write_text(json.dumps(fixture_requests, indent=2))
        (root/'received-events.json').write_text(json.dumps(events, indent=2))
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--collect', action='store_true')
    parser.add_argument('--contact-audit', action='store_true')
    parser.add_argument('--single', action='store_true')
    parser.add_argument('--hold-until-settled', action='store_true')
    args = parser.parse_args()
    root = args.output.resolve()
    if args.collect:
        collect(root, args.gui, args.contact_audit, args.single, args.hold_until_settled)
        sys.exit(0)
    root.mkdir(parents=True)
    os.environ.setdefault('ROS_DOMAIN_ID', '151')
    os.environ['GZ_PARTITION'] = f'plan_history_{os.getpid()}'
    command = ['ros2', 'launch', 'perception_sim', 'multiroom_search.launch.py', 'target:=none',
               'autostart:=false', 'live_navigation:=true', f'gui:={str(args.gui).lower()}',
               f'rviz:={str(args.gui).lower()}', f'adaptive_event_log:={root / "plans.jsonl"}',
               f'decision_log:={root / "search.jsonl"}']
    child = [sys.executable, __file__, str(root), '--collect']
    if args.gui:
        child.append('--gui')
    if args.contact_audit:
        os.environ['PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION'] = 'python'
        child.append('--contact-audit')
        command.append('contact_audit:=true')
    if args.single:
        child.append('--single')
    if args.hold_until_settled:
        child.append('--hold-until-settled')
        command.append('goal_timeout:=155.0')
    with (root/'launch.log').open('x') as log, launch_trial(command, log):
        motion = None
        if args.contact_audit:
            recorder = Path(__file__).with_name('record_safety_motion.py')
            motion = subprocess.Popen([sys.executable, str(recorder), str(root)], stdout=log, stderr=log)
        try:
            subprocess.run(child, stdout=log, stderr=log, timeout=260, check=True)
        finally:
            if motion is not None:
                (root/'motion-complete').touch()
                try:
                    motion.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    motion.terminate()
                    motion.wait(timeout=8)
