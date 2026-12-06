"""Isolated recovery and budget-development experiments (never reads held-out scenarios)."""
import argparse
import json
import os
from pathlib import Path
import shutil

from perception_sim.randomized_apartment import ROOMS, Scene, sample_clutter, sample_target
from run_phase4c import run
from run_multiroom import room_visits


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--mode', choices=('recovery', 'budgets', 'trap'), required=True)
    parser.add_argument('--domain', type=int, default=122)
    parser.add_argument('--legacy', action='store_true')
    parser.add_argument('--room', choices=ROOMS)
    args = parser.parse_args()
    root = args.output.resolve()
    root.mkdir(parents=True, exist_ok=False)
    hooks = Path(__file__).with_name('leakage_audit_hook')
    os.environ['NBV_AUDIT_REAL_GZ'] = shutil.which('gz')
    os.environ['PATH'] = f"{hooks / 'bin'}:{os.environ['PATH']}"
    if args.mode == 'trap':
        cases, deadline, attempts = [('b14-trap', 'none', 'b14-trap', 0, 58)], 35., 4
    elif args.mode == 'recovery':
        fixtures = ('b14-delayed', 'b14-temporary') if not args.legacy else ('b14-delayed',)
        cases = [(name, 'none', name, 0, 58) for name in fixtures]
        deadline, attempts = 100., 8
    else:
        world = Path(__file__).resolve().parents[1] / 'worlds/multiroom14_residential.sdf'
        scene = Scene.load(world)
        cases = []
        for i, name in enumerate(ROOMS):
            if args.room and args.room != name:
                continue
            seed = 58010 + i
            _, lower, upper = sample_clutter(scene, seed, 3)
            target = sample_target(scene, 58040 + i, lower, upper, name)
            cases.append((name, target, False, 1, seed))
        deadline, attempts = (130., 24) if args.legacy else (360., 48)
    (root/'manifest.json').write_text(json.dumps(dict(cases=cases, deadline=deadline,
                                                     attempts=attempts, legacy=args.legacy), indent=2))
    for name, target, fixture, level, seed in cases:
        os.environ['NBV_AUDIT_SEED'] = str(seed)
        trial = root / name
        result = run(trial, (name, target, 'nbv', attempts, .0008, True, fixture),
                     args.domain, deadline + 130., sim_seconds=deadline, environment='b14',
                     collect_tail=('--resources', '--contacts') if fixture else ('--resources',),
                     launch_tail=(f'clutter_level:={level}', f'clutter_seed:={seed}', 'recover_live:=true',
                                  f'live_navigation:={str(not args.legacy).lower()}',
                                  f'contact_audit:={str(bool(fixture)).lower()}',
                                  f'max_seconds:={deadline + 110.}'))
        result['room_sequence'] = room_visits(trial)
        with (root/'results.jsonl').open('a') as stream:
            stream.write(json.dumps(result) + '\n')


if __name__ == '__main__':
    main()
