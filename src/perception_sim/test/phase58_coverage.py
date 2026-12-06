"""Development trace coverage reconstructed from measured end-of-window poses or logged goals."""
import argparse
import json
from pathlib import Path

import numpy as np

from perception_sim.randomized_apartment import room
from perception_sim.search_geometry import DetectionModel, Intrinsics, Scene
from perception_sim.viewpoint_search import TargetBelief


def coverage(trace, scene):
    physical_rooms = np.array([room(x, y) for x, y, _ in scene.hypotheses])
    intrinsics = Intrinsics(160 / np.tan(np.deg2rad(35)), 160 / np.tan(np.deg2rad(35)),
                            159.5, 119.5, 320, 240)
    belief = TargetBelief(scene.hypotheses, .15)
    stations, unique, observations, summary = set(), np.zeros(len(belief.mass), bool), [], []
    model = DetectionModel()
    reached_stations = {row['selected_id'] // 8 for row in trace if row['kind'] == 'result'
                        and row.get('selected_id') is not None and row.get('navigation') == 'succeeded'}
    for row in trace:
        if row['kind'] != 'result' or row.get('observation') != 'negative':
            continue
        pose = row.get('observation_pose') or row['selected_pose']
        candidate = row['selected_id']
        if candidate is not None:
            stations.add(candidate // 8)
        q = model.likelihood(scene, intrinsics, scene.camera_at(np.asarray(pose)))
        seen = q > 0
        repeated = int(np.sum(seen & unique))
        consecutive = int(np.sum(seen & observations[-1])) if observations else 0
        mass = float(belief.mass @ q)
        belief.update('negative', q, None)
        unique |= seen
        observations.append(seen)
        summary.append(dict(decision=row['decision'], candidate=candidate, room=room(*pose[:2]),
                            likelihood_nonzero=int(seen.sum()), repeated=repeated,
                            overlap_with_previous=consecutive, predictive_detection=mass))
    return dict(distinct_stations=len(stations), distinct_visited_stations=len(reached_stations),
                unique_hypotheses=int(unique.sum()),
                prior_hypotheses=len(scene.hypotheses), observation_rooms=sorted({r['room'] for r in summary}),
                repeated=sum(row['repeated'] for row in summary),
                remaining_mass_by_room={name: float(belief.mass[:-1][physical_rooms == name].sum())
                                        for name in sorted(set(physical_rooms))},
                absent=float(belief.mass[-1]), views=summary)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('inputs', nargs='+', type=Path)
    args = parser.parse_args()
    package = Path(__file__).resolve().parents[1]
    scene = Scene.load(package / 'worlds/multiroom14_residential.sdf')
    result = {str(path): coverage([json.loads(row) for row in path.read_text().splitlines()], scene)
              for path in args.inputs}
    args.output.write_text(json.dumps(result, indent=2) + '\n')
