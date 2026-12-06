"""Capture independent B14 counterfactuals without replacing production ranking code."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

from run_phase4c import launch_trial


CASES = ('table', 'bedroom_floor', 'kitchen_floor', 'dining', 'none')


def collect(directory):
    import rclpy
    from nav_msgs.msg import Odometry, Path as PathMsg
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node('counterfactual_evaluator')
    durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    last = {}
    paths, observer = [], []
    tf_edges = set()
    velocity = []

    def receive_odom(msg):
        velocity[:] = [msg.twist.twist.linear.x, msg.twist.twist.angular.z]

    node.create_subscription(Odometry, '/odom', receive_odom, 20)

    def receive(message, key):
        last[key] = json.loads(message.data)

    for key, topic in [('nav', '/navigation/status'), ('search', '/active_search/status')]:
        node.create_subscription(String, topic, lambda msg, k=key: receive(msg, k), durable)
    node.create_subscription(String, '/target/status', lambda msg: observer.append(json.loads(msg.data)), 20)
    node.create_subscription(PathMsg, '/navigation/path',
                             lambda msg: paths.append(dict(
                                 stamp=msg.header.stamp.sec + msg.header.stamp.nanosec/1e9,
                                 frame=msg.header.frame_id,
                                 xy=[[p.pose.position.x, p.pose.position.y] for p in msg.poses])),
                             durable)
    def receive_tf(msg):
        tf_edges.update((edge.header.frame_id, edge.child_frame_id) for edge in msg.transforms)

    node.create_subscription(TFMessage, '/tf', receive_tf, 30)
    node.create_subscription(TFMessage, '/tf_static', receive_tf,
                             QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    start = node.create_client(Trigger, '/active_search/start')
    deadline = time.monotonic() + 35
    try:
        while not (last.get('nav', {}).get('ready_to_observe') and
                   sum(row['state'] == 'negative' for row in observer) >= 5 and
                   start.service_is_ready()):
            if time.monotonic() > deadline:
                raise TimeoutError('No ready navigator and negative camera frames at spawn')
            rclpy.spin_once(node, timeout_sec=.1)
        assert not any(row['state'] == 'detected' for row in observer)
        future = start.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        assert future.result() and future.result().success
        deadline = time.monotonic() + 110
        while last.get('search', {}).get('state') != 'finished':
            if time.monotonic() > deadline:
                raise TimeoutError(last)
            rclpy.spin_once(node, timeout_sec=.06)
        settle = time.monotonic() + .35
        while time.monotonic() < settle:
            rclpy.spin_once(node, timeout_sec=.06)
    finally:
        (directory/'observed.json').write_text(json.dumps(dict(paths=paths, observer=observer, terminal=last, tf_edges=sorted(tf_edges), final_velocity_m_s_rad_s=velocity)))
        graph = {}
        for name in ('residential_active_search','residential_navigator','target_observer'):
            graph[name] = dict(inputs=node.get_subscriber_names_and_types_by_node(name,'/'),
                               outputs=node.get_publisher_names_and_types_by_node(name,'/'))
        (directory/'graph.json').write_text(json.dumps(graph,indent=2))
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--cases', nargs='+', choices=CASES, default=CASES)
    parser.add_argument('--collect', action='store_true')
    parser.add_argument('--live-navigation', action='store_true')
    parser.add_argument('--randomized', action='store_true', help='Compare target RNG and clutter RNG independently')
    parser.add_argument('--seed', type=int, default=23)
    args = parser.parse_args()
    if args.collect:
        collect(args.output)
        return
    args.output.mkdir(parents=True, exist_ok=True)
    blinded = {f'run-{CASES.index(case):02d}': case for case in args.cases}
    variants = {
        'run-00': ('random', ['clutter_level:=1', 'clutter_seed:=847',
                              'target_seed:=943', 'target_room:=living']),
        'run-01': ('random', ['clutter_level:=1', 'clutter_seed:=847',
                              'target_seed:=944', 'target_room:=bedroom']),
        'run-02': ('random', ['clutter_level:=2', 'clutter_seed:=848',
                              'target_seed:=943', 'target_room:=living']),
    } if args.randomized else {label: (case, []) for label, case in blinded.items()}
    with (args.output / 'evaluator-metadata.json').open('x') as metadata:
        json.dump(dict(seed=args.seed, cases=variants if args.randomized else blinded), metadata)
    for label, (case, options) in variants.items():
        directory = (args.output / label).resolve()
        directory.mkdir()
        domain = str(210 + int(label[-2:]) if args.randomized else 200 + CASES.index(case))
        os.environ.update(ROS_DOMAIN_ID=domain, GZ_PARTITION=f'b14_leak_{os.getpid()}_{domain}')
        hook = Path(__file__).with_name('leakage_audit_hook').resolve()
        # launch_trial uses the parent's environment; the evaluator starts without the hook.
        original = os.environ.get('PYTHONPATH', '')
        original_path = os.environ['PATH']
        original_gz = shutil.which('gz')
        if not original_gz:
            raise RuntimeError('Gazebo CLI not found')
        os.environ.update(NBV_AUDIT_OUT=str(directory), PYTHONPATH=f'{hook}:{original}',
                          NBV_AUDIT_REAL_GZ=original_gz, NBV_AUDIT_SEED=str(args.seed),
                          PATH=f'{hook / "bin"}:{original_path}')
        cmd = ['ros2','launch','perception_sim','multiroom_search.launch.py', f'target:={case}',
               'max_views:=3','sim_seconds:=100.0','travel_weight:=.0008','autostart:=false',
               'gui:=false','rviz:=false',f'decision_log:={directory / "decisions.jsonl"}', *options]
        if args.live_navigation:
            cmd.append('live_navigation:=true')
        if args.randomized:
            cmd[5] = 'max_views:=2'
        with (directory/'launch.log').open('x') as log, launch_trial(cmd, log):
            os.environ['PYTHONPATH'] = original
            os.environ['PATH'] = original_path
            os.environ.pop('NBV_AUDIT_OUT')
            subprocess.run([sys.executable,__file__,str(directory),'--collect'],
                           stdout=log,stderr=log,check=True)
        print(case, 'complete', flush=True)


if __name__ == '__main__':
    main()
