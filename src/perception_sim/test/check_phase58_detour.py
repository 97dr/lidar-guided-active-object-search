"""Resend a navigation goal after an emergency stop at the persistent B14 doorway."""
import argparse
import json
from pathlib import Path
import subprocess
import sys

from nav_msgs.msg import Path as NavPath
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile

from check_navigation import Test
from run_phase4c import launch_trial


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--launch', action='store_true')
    args = parser.parse_args()
    if args.launch:
        cmd = ['ros2', 'launch', 'perception_sim', 'residential_navigation.launch.py',
               'environment:=b14', 'blocked_door:=true', 'live_navigation:=true',
               'gui:=false', 'rviz:=false', 'observe:=false', 'target:=none',
               'goal_timeout:=125.0']
        with args.output.with_suffix('.log').open('x') as log, launch_trial(cmd, log):
            subprocess.run([sys.executable, __file__, str(args.output)], stdout=log, stderr=log,
                           timeout=200., check=True)
        sys.exit(0)
    rclpy.init()
    node = rclpy.create_node('phase58_detour_evaluator')
    evaluator = Test(node)
    paths, terminals = [], []
    node.create_subscription(NavPath, '/navigation/path',
                             lambda msg: paths.append([(p.pose.position.x, p.pose.position.y) for p in msg.poses]),
                             QoSProfile(depth=8, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        for goal in ((-4.225, 2.025, 1.5708), (-4.225, 2.025, 1.5708)):
            goal_id = evaluator.start(goal)
            terminals.append(evaluator.terminal(goal_id, timeout=132))
            if terminals[-1]['state'] == 'succeeded':
                break
    finally:
        with args.output.open('x') as stream:
            json.dump(dict(terminal=terminals, paths=paths,
                           truth=[(stamp, pose.tolist()) for stamp, pose in list(evaluator.instrument.truth)]),
                      stream, indent=2)
        node.destroy_node()
        rclpy.try_shutdown()
