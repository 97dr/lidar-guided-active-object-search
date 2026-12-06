"""Compute nested development coverage at common simulated-time checkpoints."""
import argparse
import csv
from dataclasses import replace
import math
import json
from pathlib import Path

import numpy as np

from perception_sim.randomized_apartment import sample_clutter
from perception_sim.search_geometry import DetectionModel, Intrinsics, Scene, segment_blocked
from phase58_coverage import coverage
from run_multiroom import room_at


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    scene = Scene.load(Path(__file__).resolve().parents[1]/'worlds/multiroom14_residential.sdf')
    rows, details, target_checks = [], {}, {}
    manifest = json.loads((args.root/'manifest.json').read_text())
    cases = {case[0]: case for case in manifest['cases']}
    focal = 160 / math.tan(math.radians(35))
    calibration = Intrinsics(focal, focal, 159.5, 119.5, 320, 240)
    model = DetectionModel()
    for trial in sorted(path for path in args.root.iterdir() if (path/'metrics.json').exists()):
        metrics = json.loads((trial/'metrics.json').read_text())
        trace = [json.loads(line) for line in (trial/'decisions.jsonl').read_text().splitlines()]
        start = next(row['sim_s'] for row in trace if row['kind'] == 'decision')
        track = json.loads((trial/'truth-track.json').read_text())
        _, target, _, level, seed = cases[trial.name]
        if target != 'none':
            x, y, z, heading = map(float, target.split(','))
            yaw = math.radians(heading)
            marker = np.array([[x + .043 * math.cos(yaw), y + .043 * math.sin(yaw), z + .024]])
            _, low, high = sample_clutter(scene, seed, (0, 3, 7, 12)[level])
            audit = replace(scene, lower=np.vstack((scene.lower, low)), upper=np.vstack((scene.upper, high)),
                            hypotheses=marker)
            checks = []
            for row in trace:
                if row.get('observation') not in ('negative', 'confirmed'):
                    continue
                pose = row.get('observation_pose') or row['selected_pose']
                eye, axes = scene.camera_at(np.asarray(pose))
                clear = (calibration.in_view((marker - eye) @ axes)[0]
                         and not segment_blocked(eye, marker, audit.lower, audit.upper)[0])
                q = model.likelihood(audit, calibration, (eye, axes))[0]
                checks.append(dict(view=row.get('selected_id'), observation=row.get('observation'),
                                   geometric_clear=bool(clear), q=float(q),
                                   distance_m=float(np.linalg.norm(marker[0]-eye))))
            target_checks[trial.name] = checks
        for cutoff in (130, 240, 360):
            limit = start + min(cutoff, metrics['elapsed_sim_s'])
            events = [row for row in trace if row['kind'] == 'result' and (
                row.get('result_sim_s', row.get('capture_s')) or float('inf')) <= limit]
            result = coverage(events, scene)
            sequence = []
            for stamp, (x, y) in track:
                if start <= stamp <= limit:
                    name = room_at(x, y)
                    if not sequence or sequence[-1] != name:
                        sequence.append(name)
            key = trial.name + '/' + str(cutoff)
            details[key] = result
            rows.append(dict(scenario=trial.name, checkpoint_s=cutoff,
                             reached_result_by_s=min(cutoff, metrics['elapsed_sim_s']),
                             confirmed=bool(metrics['success'] and metrics['elapsed_sim_s'] <= cutoff),
                             distinct_visited_stations=result['distinct_visited_stations'],
                             distinct_negative_stations=result['distinct_stations'],
                             visited_rooms=len(set(sequence)-{'hallway'}), room_sequence=' → '.join(sequence),
                             covered_hypotheses=result['unique_hypotheses'], repeated=result['repeated'],
                             dispatched_views=sum(row['kind'] == 'decision' and row['sim_s'] <= limit
                                                  for row in trace)))
    if rows:
        with (args.root/'checkpoints.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)
        (args.root/'checkpoint-coverage.json').write_text(json.dumps(details, indent=2))
        (args.root/'target-ray-audit.json').write_text(json.dumps(target_checks, indent=2))
