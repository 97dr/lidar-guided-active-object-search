"""Generate a fixed manifest, then run paired B14 evaluations in isolated processes."""
import argparse
import csv
import json
import os
from pathlib import Path
import shutil

from perception_sim.randomized_apartment import ROOMS, Scene, sample_clutter, sample_target, visibility_count
from run_multiroom import room_visits
from run_phase4c import POLICIES, run


def create_manifest(suite, mode):
    package = Path(__file__).resolve().parents[1]
    world = package / 'worlds/multiroom14_residential.sdf'
    collision = package / 'maps/multiroom14_collision.yaml'
    scene = Scene.load(world)
    development = suite == 'development'
    keys = [(0, 0), (2, 1)] if development else [(l, i) for l in range(4) for i in range(5)]
    configurations = []
    for index, (level, replicate) in enumerate(keys):
        clutter_seed = (51000 if development else 61000) + level * 5 + replicate
        target_seed = (52000 if development else 71000) + level * 5 + replicate
        room = ROOMS[(replicate + level) % len(ROOMS)]
        region = ('surface' if room in ('living', 'dining') else 'adjacent') if replicate == 0 else 'any'
        if level == 2 and replicate == 2:
            region = 'under'
        objects, lo, hi = sample_clutter(scene, clutter_seed, (0, 3, 7, 12)[level], blocked=mode == 'lidar')
        target = sample_target(scene, target_seed, lo, hi, room, region)
        views = visibility_count(scene, collision, target, lo, hi)
        configurations.append(dict(id=f'l{level}-{replicate}', level=level, clutter_seed=clutter_seed,
                                   target_seed=target_seed, target=target, target_room=room,
                                   region=region, clutter=objects, geometric_views=views,
                                   difficulty='lattice_unobservable' if not views else 'limited' if views < 8
                                   else 'broader', gazebo_seed=31000 + index,
                                   order=[POLICIES[(index + i) % 3] for i in range(3)]))
    return configurations


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--suite', choices=('development', 'heldout'), required=True)
    parser.add_argument('--mode', choices=('policies', 'lidar', 'belief', 'absent', 'dynamic', 'near'), default='policies')
    parser.add_argument('--development-case', choices=('l0-0', 'l2-1'))
    parser.add_argument('--development-policy', choices=POLICIES)
    parser.add_argument('--replicates', type=int, choices=range(1, 6), default=5)
    parser.add_argument('--gui', action='store_true')
    parser.add_argument('--manifest-only', action='store_true')
    parser.add_argument('--weight', type=float, required=True)
    parser.add_argument('--budget', type=int, required=True)
    parser.add_argument('--seconds', type=float, required=True)
    parser.add_argument('--domain', type=int, default=118)
    args = parser.parse_args()
    if args.gui and args.suite != 'development':
        parser.error('Run held-out trials headless')
    if args.development_case and args.suite != 'development':
        parser.error('--development-case only selects development scenarios')
    if args.development_policy and (args.suite != 'development' or args.mode != 'policies'):
        parser.error('--development-policy is only available for a development policy run')
    root = args.output.resolve()
    protocol = dict(suite=args.suite, gui=args.gui, mode=args.mode, replicate_limit=args.replicates,
                    development_policy=args.development_policy,
                    fixture={'dynamic': 'northwest doorway, after first dispatched goal',
                             'near': 'hallway, during initial observation'}.get(args.mode),
                    weight=args.weight, budget=args.budget,
                    seconds=args.seconds, recover_live=True, fixed_coverage=True, scenarios=create_manifest(args.suite, args.mode))
    if args.development_case:
        protocol['development_case'] = args.development_case
    root.mkdir(parents=True, exist_ok=True)
    manifest = root / 'manifest.json'
    content = json.dumps(protocol, indent=2) + '\n'
    if manifest.exists() and manifest.read_text() != content:
        raise SystemExit('Existing manifest differs from requested protocol')
    if not manifest.exists():
        with manifest.open('x') as stream:
            stream.write(content)
    if args.manifest_only:
        return
    hook = Path(__file__).with_name('leakage_audit_hook')
    os.environ['NBV_AUDIT_REAL_GZ'] = shutil.which('gz')
    os.environ['PATH'] = f"{hook / 'bin'}:{os.environ['PATH']}"
    for scenario in protocol['scenarios']:
        if args.development_case and scenario['id'] != args.development_case:
            continue
        if int(scenario['id'].split('-')[1]) >= args.replicates:
            continue
        if (not args.development_case and args.mode in ('lidar', 'belief', 'absent', 'dynamic', 'near')
                and not scenario['id'].endswith('-0')):
            continue
        variants = {
            'policies': scenario['order'], 'lidar': ('static', 'live'),
            'belief': ('fixed-prior', 'posterior'), 'absent': scenario['order'], 'dynamic': ('static', 'live'),
            'near': ('static', 'live'),
        }[args.mode]
        if args.mode in ('lidar', 'belief', 'dynamic', 'near') and scenario['level'] % 2:
            variants = variants[::-1]
        for variant in variants:
            if args.development_policy and variant != args.development_policy:
                continue
            policy = variant if args.mode in ('policies', 'absent') else 'nbv'
            trial = root / f"{scenario['id']}-{variant}"
            if (trial / 'metrics.json').exists():
                continue
            os.environ['NBV_AUDIT_SEED'] = str(scenario['gazebo_seed'])
            target = 'none' if args.mode == 'absent' else scenario['target']
            fixture = {'dynamic': 'b14-delayed', 'near': 'b14-near'}.get(args.mode, False)
            result = run(trial, (scenario['id'], target, policy, args.budget,
                                args.weight, variant != 'static', fixture), args.domain, args.seconds + 90.,
                         sim_seconds=args.seconds, environment='b14', gui=args.gui,
                         collect_tail=('--resources', '--screenshots') if args.gui else ('--resources',),
                         launch_tail=(f"clutter_level:={scenario['level']}",
                                      f"clutter_seed:={scenario['clutter_seed']}", 'recover_live:=true', 'fixed_coverage:=true',
                                      f"update_belief:={str(variant != 'fixed-prior').lower()}",
                                      f"blocked_door:={str(args.mode == 'lidar').lower()}"))
            result['condition'] = variant
            result['level'] = scenario['level']
            result['difficulty'] = scenario['difficulty'] if target != 'none' else 'absent'
            result['seed'] = scenario['gazebo_seed']
            resources = trial / 'resources.json'
            if resources.exists():
                result.update({key: value for key, value in json.loads(resources.read_text()).items()
                               if key not in ('start', 'end')})
            localization = trial / 'localization.json'
            if localization.exists():
                result.update(json.loads(localization.read_text()))
            decisions = [json.loads(row) for row in (trial / 'decisions.jsonl').read_text().splitlines()]
            result['valid_observations'] = sum(row.get('observation') in ('negative', 'confirmed')
                                               for row in decisions if row['kind'] == 'result')
            result['cancelled_movements'] = sum(row.get('navigation') == 'cancelled'
                                               for row in decisions if row['kind'] == 'result')
            result['navigation_failures'] = sum(row.get('navigation') in ('failed', 'rejected')
                                                for row in decisions if row['kind'] == 'result')
            result['live_recoveries'] = sum(row['kind'] == 'live_retry' for row in decisions)
            result['invalid_retries'] = sum(row['kind'] == 'observation_retry' for row in decisions)
            result['room_sequence'] = room_visits(trial)
            with (root / 'results.jsonl').open('a') as stream:
                stream.write(json.dumps(result) + '\n')
            rows = [json.loads(line) for line in (root / 'results.jsonl').read_text().splitlines()]
            with (root / 'results.csv').open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
                writer.writeheader()
                writer.writerows(rows)


if __name__ == '__main__':
    main()
