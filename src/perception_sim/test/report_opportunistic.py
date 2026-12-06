"""Reduce baseline and opportunistic Test 3 timing and native Gazebo XY tracks."""
import argparse
import json
from pathlib import Path

import numpy as np


def load(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def summarize(folder):
    decisions = load(folder / 'decisions.jsonl')
    observations = load(folder / 'observer.jsonl')
    track = json.loads((folder / 'truth-track.json').read_text())
    t = np.asarray([row[0] for row in track])
    poses = np.asarray([row[1] for row in track])
    distance = np.r_[0., np.cumsum(np.linalg.norm(np.diff(poses, axis=0), axis=1))]
    terminal = next(row for row in decisions if row['kind'] == 'finished')
    confirmation = next((row for row in decisions if row.get('observation') == 'confirmed'), {})
    start = next(row['sim_s'] for row in decisions if row['kind'] == 'decision')
    positives = sorted({row['stamp']['sec'] + row['stamp']['nanosec'] / 1e9
                        for row in observations if row.get('state') == 'detected' and row.get('stamp')})

    def speed_at(stamp, window=.16):
        return (np.interp(stamp + window, t, distance) - np.interp(stamp - window, t, distance)) / (2 * window)

    moving = [stamp for stamp in positives if start <= stamp <= terminal['sim_s'] and speed_at(stamp) > .04]
    first = moving[0] if moving else None
    events = [row for row in decisions if row['kind'] == 'opportunity_verification']
    return dict(outcome=terminal['outcome'], decision=confirmation.get('decision'),
                elapsed_sim_s=terminal['elapsed_sim_s'], first_capture_s=next(iter(positives), None),
                first_translating_capture_s=first, translating_captures=len(moving),
                confirmation_capture_s=confirmation.get('capture_s'), confirmation_terminal_s=terminal['sim_s'],
                truth_track_first_s=float(t[0]),
                truth_travel_after_first_translating_detection_m=float(np.interp(terminal['sim_s'], t, distance)
                    - np.interp(first, t, distance)) if first is not None else None,
                opportunity_verifications=events)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--enabled', default='enabled-release')
    args = parser.parse_args()
    report = {arm: summarize(args.root/arm) for arm in ('baseline', args.enabled)}
    with (args.root/'comparison.json').open('w') as stream:
        json.dump(report, stream, indent=2)
    print(json.dumps(report, indent=2))
