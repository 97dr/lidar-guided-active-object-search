"""Re-evaluate frozen NBV inputs with the production choose method and evaluator-only labels."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import runpy
from types import MethodType, SimpleNamespace

import numpy as np

from audit_leakage import CASES
from perception_sim.multiroom_scenarios import TARGETS_14
from perception_sim.navigation import Grid, Planner
from perception_sim.search_geometry import DetectionModel, Intrinsics, Scene, segment_blocked
from perception_sim.viewpoint_search import Candidates, TargetBelief, TravelField
from verify_multiroom14 import WORLD, MAP


def jsonl(file):
    return [json.loads(line) for line in file.read_text().splitlines()]


def checksum(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def digest(matrix):
    return hashlib.sha256(np.ascontiguousarray(matrix).tobytes()).hexdigest()


def replay(snapshot, prior, prior_negative, weight):
    cls = runpy.run_path(str(WORLD.parents[1] / 'scripts/residential_active_search'))['ActiveSearch']
    scene = Scene.load(WORLD)
    planner = Planner(Grid.load(MAP))
    candidates = Candidates(snapshot['poses'], snapshot['cells'], snapshot['fixed_order'])
    emitted = []
    state = SimpleNamespace(
        scene=scene, candidates=candidates, planner=planner, travel=TravelField(planner),
        belief=TargetBelief(snapshot['hypotheses']), pose=snapshot['pose'].copy(),
        eligible=snapshot['eligible'].copy(), q_cache=snapshot['cache'],
        camera_centers=snapshot['camera_centers'], policy='nbv', weight=weight,
        turn_equivalent=.20, live_constraints=True, recover_live=False,
        before_negative=prior if prior_negative else None, attempts=1, clock_ns=0,
        nav={'goal_id': 0}, ready=lambda: True, hits=lambda: snapshot['hits'],
        visual=SimpleNamespace(publish_candidates=lambda _: None, publish_selected=lambda _: None),
        goal_pub=SimpleNamespace(publish=emitted.append),
        get_logger=lambda: SimpleNamespace(info=lambda _: None),
        log=lambda *_, **__: None, state_change=lambda _: None,
    )
    state.belief.mass = snapshot['belief'].copy()
    state.decision_row = MethodType(cls.decision_row, state)
    cls.choose(state)
    assert len(emitted) == 1
    return state.pending


def summarize(root):
    manifest = json.loads((root / 'evaluator-metadata.json').read_text())
    cases, detail = [], {}
    snapshot = None
    for run, case in manifest['cases'].items():
        path = root / run
        data = np.load(path / 'initial-inputs.npz')
        log = jsonl(path / 'decisions.jsonl')
        assert f'[audit] Gazebo Sim RNG seed {manifest["seed"]}' in (path/'launch.log').read_text()
        obs = jsonl(path / 'observation-inputs.jsonl')[0]
        score = jsonl(path / 'score-inputs.jsonl')[0]
        observed = json.loads((path / 'observed.json').read_text())
        goal = next(row for row in log if row['kind'] == 'decision' and row['selected_id'] is not None)
        assert goal['selected_id'] == score['selected']
        paths = [v for v in observed['paths'] if v['xy']]
        graph = json.loads((path/'graph.json').read_text())
        limit = next(row for row in log if row['kind'] == 'finished')
        selected = score['scored'][score['selected']]
        before_dispatch = [frame['state'] for frame in observed['observer'] if frame.get('stamp')
                           and frame['stamp']['sec'] + frame['stamp']['nanosec']/1e9 <= goal['sim_s']]
        assert before_dispatch and set(before_dispatch) == {'negative'}
        first_path = paths[0]['xy']
        params = json.loads((path/'coordinator-parameters.json').read_text())
        assert not any(k in params for k in ('target', 'target_pose', 'target_room', 'scenario'))
        assert not any(name.startswith(('/world/', '/gazebo/', '/model/'))
                       for node in graph.values() for name, _ in node['inputs'])
        assert all('television_remote' not in name for pair in observed['tf_edges'] for name in pair)
        assert 'detected' not in obs['states'] and paths
        assert np.allclose(paths[0]['xy'][-1], selected['pose'][:2])
        result = dict(case=case, run=run, pose=score['pose'], initial_outcome=obs['outcome'],
                      initial_frame_statuses=obs['states'], raw_spawn_negative_frames=len(before_dispatch),
                      prior_sha256=score['prior_sha256'],
                      candidates_sha256=score['candidates_sha256'], cache_sha256=score['cache_sha256'],
                      posterior_sha256=score['posterior_sha256'], raw_scan_sha256=digest(data['scan']),
                      live_hits=score['live_hits'], selected_id=score['selected'],
                      selected_pose=selected['pose'], expected_detection=selected['expected_detection'],
                      path_cost_m=selected['path_cost_m'], utility=selected['utility'],
                      first_path=first_path, first_path_sha256=digest(np.asarray(first_path, dtype=np.float64)),
                      first_path_length_m=float(np.linalg.norm(np.diff(first_path, axis=0), axis=1).sum()),
                      termination=limit['outcome'])
        if snapshot is None:
            snapshot = data
        reference = snapshot['scan']
        same_validity = np.array_equal(np.isfinite(reference), np.isfinite(data['scan']))
        shared = np.isfinite(reference) & np.isfinite(data['scan'])
        result.update(scan_equal=bool(np.array_equal(reference, data['scan'], equal_nan=True)),
                      same_scan_finite_mask=same_validity,
                      max_scan_difference_m=float(np.max(np.abs(reference[shared]-data['scan'][shared]))),
                      rms_scan_difference_m=float(np.sqrt(np.mean((reference[shared]-data['scan'][shared])**2))))
        cases.append(result)
        detail[case] = [score['scored'][index] for index in score['top10']]
    first_case = next(iter(manifest['cases']))
    first_path = root / first_case
    before = np.load(first_path/'prior.npy')
    recorded = jsonl(first_path/'observation-inputs.jsonl')[0]
    replays = []
    for evaluation_label in CASES:
        # Metadata stays in this evaluator; the real choose method receives identical arrays.
        replayed = replay(snapshot, before, recorded['outcome'] == 'negative', .0008)
        replays.append(dict(evaluation_label=evaluation_label, evaluation_target_pose=TARGETS_14.get(evaluation_label),
                            selected_id=replayed['selected_id'],
                            utility=replayed['utility']))
    return dict(cases=cases, top10=detail, replay=replays,
                canonical_files={file.name: checksum(file) for file in (
                    WORLD, MAP, MAP.with_suffix('.pgm'), MAP.with_name('multiroom14_lidar_slice.yaml'),
                    MAP.with_name('multiroom14_lidar_slice.pgm'))})


def historical(path):
    rows = jsonl(path/'decisions.jsonl')
    first = next(row for row in rows if row['kind']=='decision' and row['selected_id'] is not None)
    scene, planner = Scene.load(WORLD), Planner(Grid.load(MAP))
    candidates, model = Candidates.sample(planner, .85), DetectionModel()
    info = json.loads((path/'camera.json').read_text())
    k = info['k']
    calibration = Intrinsics(k[0], k[4], k[2], k[5], info['width'], info['height'])
    cache = np.stack([model.likelihood(scene, calibration, scene.camera_at(v)) for v in candidates.poses])
    pose = np.array(first['pose'])
    prior = TargetBelief(scene.hypotheses).mass
    cost = TravelField(planner).costs(pose[:2], candidates.cells, np.empty((0, 2)))
    turn = .20 * np.abs((candidates.poses[:,2] - pose[2] + np.pi) % (2*np.pi) - np.pi)
    utility = cache @ prior - .0008*(cost+turn)
    utility[~candidates.novel(pose)] = -np.inf

    def room(v):
        x, y = v[:2]
        return ('living' if x < 0 else 'kitchen') if y > 1 else (
            ('bedroom' if x < 0 else 'dining') if y < -1 else 'hallway')

    detail = {}
    for label in ('hallway','living','kitchen','bedroom','dining'):
        indices = np.array([i for i,v in enumerate(candidates.poses) if room(v)==label])
        i = int(indices[np.argmax(utility[indices])])
        q = cache[i]
        eye, axes = scene.camera_at(candidates.poses[i])
        geometry = calibration.in_view((scene.hypotheses-eye) @ axes) & ~segment_blocked(
            eye, scene.hypotheses, scene.lower, scene.upper)
        detail[label] = dict(id=i, pose=candidates.poses[i].tolist(), probability=float(q@prior),
                             geometric_visible=int(geometry.sum()), nonzero_likelihood=int(np.count_nonzero(q)),
                             covered_prior_mass=float(prior[q>0].sum()), path_cost_m=float(cost[i]),
                             turn_equivalent_m=float(turn[i]), travel_penalty=float(.0008*(cost[i]+turn[i])),
                             utility=float(utility[i]))
    primary = detail['living']
    assert primary['id'] == first['selected_id']
    assert np.isclose(primary['utility'], first['utility'])
    chosen_q = cache[first['selected_id']][:-1]
    layer = np.asarray(scene.layer)
    by_support = {name: dict(nonzero_hypotheses=int(np.count_nonzero(chosen_q[layer == name])),
                             expected_detection=float(chosen_q[layer == name].sum() * prior[0]))
                  for name in sorted(set(scene.layer)) if np.any(chosen_q[layer == name] > 0.)}
    return dict(logged_first=first, selected_likelihood_by_support=by_support, first_observation=next(row for row in rows if row['kind']=='result'),
                best_by_room=detail)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root',type=Path)
    args = parser.parse_args()
    report = summarize(args.root/'seeded')
    report['historical'] = historical(args.root.parent/'environment-b14/search')
    (args.root/'comparison.json').write_text(json.dumps(report, indent=2))
    with (args.root/'initial-viewpoints.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(report['cases'][0]))
        writer.writeheader()
        writer.writerows(report['cases'])
    top = [dict(case=case, rank=index, **row) for case, scores in report['top10'].items()
           for index, row in enumerate(scores, start=1)]
    with (args.root/'top10.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(top[0]))
        writer.writeheader()
        writer.writerows(top)

if __name__ == '__main__':
    main()
