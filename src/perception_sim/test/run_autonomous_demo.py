"""Run a full autonomous B14 demonstration with persistent randomized clutter."""
import argparse
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys

from run_phase4c import launch_trial


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--target-seed', type=int, required=True)
    parser.add_argument('--clutter-seed', type=int, required=True)
    parser.add_argument('--clutter-level', type=int, choices=(1, 2, 3), default=2)
    parser.add_argument('--sim-seed', type=int, default=31)
    parser.add_argument('--domain', type=int, default=163)
    parser.add_argument('--seconds', type=int, default=160)
    parser.add_argument('--static-viewpoint-scoring', action='store_true')
    display = parser.add_mutually_exclusive_group()
    display.add_argument('--gui', action='store_true', help='show Gazebo and RViz')
    display.add_argument('--rviz-only', action='store_true', help='keep Gazebo headless')
    args = parser.parse_args()
    gazebo = shutil.which('gz')
    if gazebo is None:
        parser.error('source the ROS Jazzy and workspace setup files before running the demo')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    hooks = Path(__file__).with_name('leakage_audit_hook')
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), GZ_PARTITION=f'autonomous_demo_{os.getpid()}',
                      NBV_AUDIT_REAL_GZ=gazebo, NBV_AUDIT_SEED=str(args.sim_seed),
                      PATH=f'{hooks / "bin"}:{os.environ["PATH"]}',
                      PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION='python')
    rviz = args.gui or args.rviz_only
    command = [
        'ros2', 'launch', 'perception_sim', 'multiroom_search.launch.py',
        'environment:=b14', 'target:=random', f'target_seed:={args.target_seed}',
        f'clutter_seed:={args.clutter_seed}', f'clutter_level:={args.clutter_level}',
        'policy:=nbv', 'travel_weight:=0.0008', 'max_views:=24', 'goal_timeout:=125.0',
        f'sim_seconds:={float(args.seconds)}', f'max_seconds:={float(args.seconds + 65)}',
        f'live_constraints:={str(not args.static_viewpoint_scoring).lower()}',
        'live_navigation:=true', 'adaptive_replan:=true', 'recover_live:=true',
        'opportunistic_detection:=true', 'contact_audit:=true', 'update_belief:=true',
        f'gui:={str(args.gui).lower()}', f'rviz:={str(rviz).lower()}',
        f'decision_log:={output / "decisions.jsonl"}',
        f'adaptive_event_log:={output / "plans.jsonl"}',
    ]
    (output/'protocol.json').write_text(json.dumps(dict(args=vars(args), command=command), default=str, indent=2))
    collect = [sys.executable, str(Path(__file__).with_name('run_phase4c.py')), '_collect',
               str(output), str(args.seconds + 100), '--contacts', '--resources', '--adaptive',
               '--verify-plan-display']
    if rviz:
        collect.append('--screenshots')
    with (output/'launch.log').open('x') as log, launch_trial(command, log):
        subprocess.run(collect, stdout=log, stderr=log, check=True)
