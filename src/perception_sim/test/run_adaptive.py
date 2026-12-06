"""Launch one B14 adaptive-replanning trial in its own DDS and Gazebo domains."""
import argparse
import os
from pathlib import Path
import shutil
import subprocess
import sys

from run_phase4c import launch_trial


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--scenario', choices=('a', 'b', 'c', 'temporary', 'near', 'cleared'), required=True)
    parser.add_argument('--scoring', choices=('live', 'static'), default='live')
    parser.add_argument('--seed', type=int, default=31)
    parser.add_argument('--domain', type=int, default=141)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--safety-audit', action='store_true')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), GZ_PARTITION=f'adaptive_{os.getpid()}')
    hooks = Path(__file__).with_name('leakage_audit_hook')
    os.environ.update(NBV_AUDIT_REAL_GZ=shutil.which('gz'), NBV_AUDIT_SEED=str(args.seed),
                      PATH=f'{hooks / "bin"}:{os.environ["PATH"]}')
    gui = str(args.gui).lower()
    fixture = args.scenario != 'a'
    command = [
        'ros2', 'launch', 'perception_sim', 'multiroom_search.launch.py', 'environment:=b14',
        'target:=bedroom_floor', 'policy:=nbv', 'travel_weight:=0.0008', 'max_views:=3',
        'sim_seconds:=185.0', 'max_seconds:=245.0', 'goal_timeout:=160.0',
        'live_navigation:=true', 'recover_live:=true', 'contact_audit:=true',
        f'live_constraints:={str(args.scoring == "live").lower()}',
        f'autostart:={str(not fixture).lower()}', f'gui:={gui}', f'rviz:={gui}',
        f'decision_log:={output / "decisions.jsonl"}',
    ]
    collect = [sys.executable, str(Path(__file__).with_name('run_phase4c.py')),
               '_collect', str(output), '260', '--contacts', '--resources', '--adaptive']
    if fixture:
        collect += ['--fixtures', 'b14-near' if args.scenario == 'near' else f'adaptive-{args.scenario}']
    if args.gui:
        collect += ['--screenshots']
    if args.safety_audit:
        os.environ['PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION'] = 'python'
        collect += ['--safety-audit']
    import json
    (output/'protocol.json').write_text(json.dumps(vars(args), default=str, indent=2))
    with (output/'launch.log').open('x') as log, launch_trial(command, log):
        subprocess.run(collect, stdout=log, stderr=log, check=True)
