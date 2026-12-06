"""Frozen Phase 5 pairs and sequential evaluation using fresh simulator processes."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

from run_phase4c import POLICIES, run

# Fixed by floor plan, start variety and support before benchmark execution.
# Every scenario gets all three policies in a cyclic order.
HOLDOUT = (
    ('entry-east', '0.86,-0.35,0,15', 'default', 'open'),
    ('living-rug', '-1.32,0.70,0.005,75', 'default', 'living clutter'),
    ('table-north', '-1.51,1.49,0.376,65', 'default', 'elevated'),
    ('dining-west', '1.97,-1.91,0,108', 'default', 'dining clutter'),
    ('kitchen-aisle', '2.54,1.60,0.008,105', 'default', 'kitchen clutter'),
    ('sofa-recess', '-2.86,1.88,0.005,70', 'default', 'under furniture'),
    ('entry-from-table', '0.82,0.42,0,120', 'table_view', 'open'),
    ('table-south', '-1.78,1.16,0.376,120', 'kitchen_view', 'elevated'),
    ('living-from-kitchen', '-1.27,0.84,0.005,140', 'kitchen_view', 'living clutter'),
    ('dining-east', '2.46,-2.04,0,72', 'kitchen_view', 'dining clutter'),
    ('kitchen-east', '2.72,1.33,0.008,35', 'table_view', 'kitchen clutter'),
    ('refrigerator-recess', '3.51,0.67,0.008,115', 'kitchen_view', 'behind appliance'),
)
ABSENT = (('absent-default', 'none', 'default', 'absent'),
          ('absent-kitchen', 'none', 'kitchen_view', 'absent'))
FLOOR_STATIONS = ('0.56,-0.43,26', '-0.43,-0.54,16', '-1.62,-0.40,8', '-2.23,-0.39,7')
CALIBRATION = {
    'floor-oblique': ('1.48,0.04,0,25', FLOOR_STATIONS),
    'floor-rotated': ('1.48,0.04,0,105', FLOOR_STATIONS),
    'elevated': ('table', ('-0.54,1.28,180', '-0.37,0.42,145', '0.47,0.12,150')),
    'sofa': ('under_sofa', ('-2.375,0.825,135', '-2.375,0.175,135', '-2.375,-0.475,135',
                            '0.225,0.175,180')),
}
DEMO = ('classroom-table', 'table', 'default', 'demonstration')
BUDGET = 7
DEADLINE = 75.
WEIGHT = .012
MODEL = 'original 2.4 m assumed likelihood'


def benchmark_cases(places):
    for index, (name, target, start, category) in enumerate(places):
        order = POLICIES[index % 3:] + POLICIES[:index % 3]
        for policy in order:
            yield name, target, start, category, policy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', choices=('calibration', 'benchmark', 'demo', 'live'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--domain', type=int, default=90)
    parser.add_argument('--headless', action='store_true')
    args = parser.parse_args()
    for name, value in (('LIBGL_ALWAYS_SOFTWARE', '1'), ('GALLIUM_DRIVER', 'llvmpipe'),
                        ('QT_QPA_PLATFORM', 'xcb')):
        os.environ.setdefault(name, value)
    if args.suite == 'calibration':
        if not 0 <= args.domain <= 233 - len(CALIBRATION):
            parser.error('DDS domain range exceeds 0–232')
        args.output.mkdir(parents=True)
        probe = Path(__file__).with_name('probe_phase4c.py')
        for number, (name, (placement, stations)) in enumerate(CALIBRATION.items()):
            env = os.environ | {'ROS_DOMAIN_ID': str(args.domain + number)}
            subprocess.run([sys.executable, str(probe), '--launch', placement,
                            str(args.output / name), '--', *stations], env=env, check=True)
        return
    cases = (list(benchmark_cases(HOLDOUT + ABSENT)) if args.suite == 'benchmark'
             else [(*DEMO, 'nbv')] * 3)
    factors = [(True, False, False)] * len(cases)
    if args.suite == 'live':
        experiments = (
            ('east-box', 'one-fixture', False, False),
            ('east-box', 'one-fixture', True, False),
            ('two-boxes', 'two-fixtures', True, False),
            ('two-boxes', 'two-fixtures', False, False),
            ('temporary-block', 'temporary-gate', True, False),
            ('temporary-block', 'temporary-gate', True, True),
            ('persistent-block', 'persistent-gate', True, True),
        )
        cases = [(name, 'table' if 'box' in name else 'none', 'default',
                  'unexpected obstacle', 'nbv') for name, _, _, _ in experiments]
        factors = [(live, fixture, recover) for _, fixture, live, recover in experiments]
    if not 0 <= args.domain <= 233 - len(cases):
        parser.error('DDS domain range exceeds 0–232')
    args.output.mkdir(parents=True)
    protocol = dict(model=MODEL, max_views=BUDGET, deadline_s=DEADLINE,
                    travel_weight=WEIGHT, cases=cases, factors=factors)
    (args.output / 'protocol.json').write_text(json.dumps(protocol, indent=2))
    with (args.output / 'summary.jsonl').open('x', buffering=1) as summary:
        for index, (name, target, start, category, policy) in enumerate(cases):
            live, fixture, recover = factors[index]
            location = args.output.resolve() / f'{index:02d}-{name}-{policy}'
            result = run(location, (name, target, policy, BUDGET, WEIGHT, live, fixture),
                         args.domain + index, 145., gui=args.suite == 'demo' and not args.headless,
                         start_pose=start, sim_seconds=DEADLINE, capture=args.suite != 'benchmark',
                         collect_tail=('--screenshots',)
                         if args.suite == 'demo' and not args.headless else (),
                         launch_tail=(f'recover_live:={str(recover).lower()}',
                                      f'presentation:={str(args.suite != "benchmark").lower()}'))
            result.update(target_category=category, directory=str(location), recover_live=recover)
            print(json.dumps(result), file=summary)
            print(name, policy, result['termination'], result.get('elapsed_sim_s'), flush=True)


if __name__ == '__main__':
    main()
