"""Reproduce either isolated Test 3 arm without overwriting an existing run."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

from run_phase4c import launch_trial


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--mode', choices=('baseline', 'enabled'), required=True)
    parser.add_argument('--domain', type=int, required=True)
    args = parser.parse_args()
    result = args.output.resolve()
    result.mkdir(parents=True)
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), GZ_PARTITION=f'opportunity_{os.getpid()}')
    command = [
        'ros2', 'launch', 'perception_sim', 'multiroom_search.launch.py',
        'environment:=b14', 'target:=random', 'target_seed:=20261204', 'clutter_seed:=12345',
        'clutter_level:=2', 'policy:=nbv', 'travel_weight:=0.0008', 'max_views:=96',
        'max_seconds:=720.0', 'sim_seconds:=720.0', 'live_constraints:=true',
        'live_navigation:=true', 'recover_live:=true', 'contact_audit:=true',
        f'opportunistic_detection:={str(args.mode == "enabled").lower()}',
        'gui:=false', 'rviz:=false', f'decision_log:={result / "decisions.jsonl"}',
    ]
    evaluator = Path(__file__).with_name('run_phase4c.py')
    with (result/'launch.log').open('x') as log, launch_trial(command, log):
        subprocess.run([sys.executable, str(evaluator), '_collect', str(result), '748', '--resources'],
                       stdout=log, stderr=log, check=True)
