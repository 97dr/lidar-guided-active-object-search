"""Run balanced isolated Environment B trials and score rooms from evaluator-only rover tracks."""
import argparse
import csv
import fcntl
import json
import os
from pathlib import Path

from phase4c_metrics import summarize
from run_phase4c import POLICIES, run


# Chosen before running policies. One target in each room and a shared absent control.
PILOT = ('table', 'bedroom_floor', 'kitchen_floor', 'dining', 'none')
ATTEMPTS = 16
SIM_SECONDS = 130.


def room_at(x, y):
    if y > 1.03:
        return 'living' if x < 0. else 'kitchen'
    if y < -1.03:
        return 'bedroom' if x < 0. else 'dining'
    return 'hallway'


def room_visits(directory):
    path = directory / 'decisions.jsonl'
    track = directory / 'truth-track.json'
    if not (path.exists() and track.exists()):
        return []
    trace = [json.loads(line) for line in path.read_text().splitlines()]
    start = next((row['sim_s'] for row in trace if row['kind'] == 'decision'), None)
    end = next((row['sim_s'] for row in trace if row['kind'] == 'finished'), None)
    if start is None or end is None:
        return []
    states = []
    for stamp, (x, y) in json.loads(track.read_text()):
        if start <= stamp <= end:
            room = room_at(x, y)
            if not states or states[-1] != room:
                states.append(room)
    return states


def recover_terminal(directory):
    # A session interruption can leave a complete trace before the parent wrote its summary.
    names = ('metadata.json', 'decisions.jsonl', 'truth-track.json', 'graph.json')
    if not all((directory / name).is_file() for name in names):
        return None
    trace = [json.loads(line) for line in (directory / 'decisions.jsonl').read_text().splitlines()
             if line.strip()]
    if not trace or trace[-1]['kind'] != 'finished':
        return None
    metadata = json.loads((directory / 'metadata.json').read_text())
    truth = json.loads((directory / 'truth-track.json').read_text())
    return summarize(trace, truth, metadata['reference_marker_m'], **metadata,
                     wall_runtime_s=None, evaluator_exit=None, recovered_terminal_trace=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', choices=('pilot', 'demo'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--domain', type=int, default=150)
    parser.add_argument('--resume', action='store_true', help='Continue the existing suite without overwriting traces')
    parser.add_argument('--max-new', type=int, help='Limit new trials for this invocation')
    parser.add_argument('--headless', action='store_true', help='Hide GUI during development demo checks')
    parser.add_argument('--travel-weight', type=float, default=None, help='Demo only; pilot weight is fixed')
    parser.add_argument('--target', default='table', help='Demonstration target only')
    args = parser.parse_args()
    for key, val in (('LIBGL_ALWAYS_SOFTWARE', '1'), ('GALLIUM_DRIVER', 'llvmpipe'),
                     ('QT_QPA_PLATFORM', 'xcb'), ('OPENBLAS_NUM_THREADS', '1')):
        os.environ.setdefault(key, val)
    if args.suite == 'pilot' and args.travel_weight is not None:
        parser.error('The pilot weight is frozen at .012.')
    weight = .012 if args.travel_weight is None else args.travel_weight
    cases = [(name, policy) for i, name in enumerate(PILOT)
             for policy in POLICIES[i % 3:] + POLICIES[:i % 3]]
    if args.suite == 'demo':
        cases = [(args.target, 'nbv')]
    if not 0 <= args.domain <= 233 - len(cases):
        parser.error('The DDS domain range must fit within 0–232.')
    args.output.mkdir(parents=True, exist_ok=args.resume)
    protocol = dict(cases=[list(case) for case in cases], max_views=ATTEMPTS,
                    sim_seconds=SIM_SECONDS, travel_weight=weight, start='hallway at (-0.1, 0, 0 rad)')
    config = args.output / 'protocol.json'
    summary = args.output / 'summary.jsonl'
    records = []
    if args.resume:
        assert json.loads(config.read_text()) == protocol
    else:
        with config.open('x') as file:
            json.dump(protocol, file, indent=2)
    new_trials = 0
    with summary.open('a+' if args.resume else 'x+', buffering=1) as log:
        fcntl.flock(log, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if args.resume:
            log.seek(0)
            records = [json.loads(line) for line in log if line.strip()]
            assert [[row['scenario'], row['policy']] for row in records] == protocol['cases'][:len(records)]
        for i, (target, policy) in enumerate(cases[len(records):], start=len(records)):
            trial = args.output.resolve() / f'{i:02d}-{target}-{policy}'
            result = recover_terminal(trial) if args.resume and trial.exists() else None
            if result is None:
                if args.max_new is not None and new_trials >= args.max_new:
                    break
                demo = args.suite == 'demo'
                gui = demo and not args.headless
                original, retry = trial, 1
                while trial.exists():
                    trial = original.with_name(f'{original.name}-retry-{retry}')
                    retry += 1
                result = run(trial, (target, target, policy, ATTEMPTS, weight, True, False),
                             args.domain + i, 220., gui=gui, sim_seconds=SIM_SECONDS,
                             environment='b', capture=demo,
                             collect_tail=('--resources', '--screenshots') if gui else ('--resources',))
                new_trials += 1
            result.update(visit_sequence=room_visits(trial), directory=trial.name)
            result['rooms_visited'] = len(set(result['visit_sequence']) - {'hallway'})
            records.append(result)
            log.write(json.dumps(result) + '\n')
            print(target, policy, result['termination'], result['visit_sequence'], flush=True)
    if len(cases) != len(records):
        return
    fields = list(dict.fromkeys(key for row in records for key in row))
    with (args.output / 'summary.csv').open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(records)


if __name__ == '__main__':
    main()
