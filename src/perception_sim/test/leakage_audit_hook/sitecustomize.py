"""Opt-in evaluator profiler. No planner methods are replaced."""
import os
import sys
from pathlib import Path


if os.environ.get('NBV_AUDIT_OUT') and Path(sys.argv[0]).name == 'residential_active_search':
    import hashlib
    import json
    import time
    import numpy as np

    out = Path(os.environ['NBV_AUDIT_OUT'])
    count = 0
    eligible = None
    before_observation = None

    def digest(array):
        return hashlib.sha256(np.ascontiguousarray(array).tobytes()).hexdigest()

    def profile(frame, event, value):
        global count, eligible, before_observation
        if not frame.f_code.co_filename.endswith('/residential_active_search'):
            return
        method = frame.f_code.co_name
        data = frame.f_locals
        instance = data.get('self')
        if method == '__init__' and event == 'return' and hasattr(instance, 'belief'):
            prior = instance.belief.mass
            np.save(out / 'prior.npy', prior)
            names = instance.list_parameters([], depth=0).names
            (out / 'coordinator-parameters.json').write_text(json.dumps(
                {name: instance.get_parameter(name).value for name in names}, indent=2))
        elif method == 'record_observation' and event == 'call':
            before_observation = instance.belief.mass.copy()
        elif method == 'record_observation' and event == 'return':
            posterior_error = None
            if data.get('outcome') == 'negative' and data.get('q') is not None:
                q = data['q']
                calculated = before_observation * (1. - q)
                calculated /= calculated.sum()
                posterior_error = float(np.max(np.abs(calculated - instance.belief.mass)))
                np.savez_compressed(out / f'negative-{instance.attempts:02}.npz',
                                    prior=before_observation, likelihood=q,
                                    posterior=instance.belief.mass)
            with (out / 'observation-inputs.jsonl').open('a') as stream:
                stream.write(json.dumps(dict(
                    states=[f.state for f in data.get('frames', ())], outcome=data.get('outcome'),
                    bayes_recompute_max_abs_error=posterior_error,
                    pose=instance.pose.tolist(), forced_invalid=bool(data.get('force_invalid', False)),
                    pose_age_s=time.monotonic()-instance.pose_arrived,
                    nav_age_s=time.monotonic()-instance.nav_arrived, likelihood_nonzero=int(np.count_nonzero(data.get('q'))),
                    outside=float(instance.belief.mass[-1]))) + '\n')
        elif method == 'choose' and event == 'call':
            eligible = instance.eligible.copy()
        elif method == 'choose' and event == 'return' and 'i' in data and 'valid' in data:
            count += 1
            if count == 1:
                msg = instance.scan
                np.savez_compressed(out / 'initial-inputs.npz', cache=instance.q_cache,
                                    poses=instance.candidates.poses, cells=instance.candidates.cells,
                                    fixed_order=instance.candidates.fixed_order,
                                    camera_centers=instance.camera_centers, eligible=eligible,
                                    belief=instance.belief.mass, pose=instance.pose, hits=data['hits'],
                                    scan=np.asarray(msg.ranges, dtype=np.float32),
                                    scan_angles=[msg.angle_min, msg.angle_increment],
                                    hypotheses=instance.scene.hypotheses)
            with (out / 'score-inputs.jsonl').open('a') as stream:
                stream.write(json.dumps(dict(
                    call=count, selected=int(data['valid'][0][0]), pose=instance.pose.tolist(),
                    prior_sha256=digest(np.load(out / 'prior.npy')),
                    cache_sha256=digest(instance.q_cache), candidates_sha256=digest(instance.candidates.poses),
                    posterior_sha256=digest(instance.belief.mass), live_hits=len(data['hits']),
                    top10=data['ordered'][:10].tolist(),
                    scored=[dict(id=int(i), pose=instance.candidates.poses[i].tolist(),
                                 expected_detection=float(data['probabilities'][i]),
                                 path_cost_m=float(data['travel'][i]) if np.isfinite(data['travel'][i]) else None,
                                 turn_equivalent_m=float(data['rotation_m'][i]),
                                 utility=float(data['utility'][i]) if np.isfinite(data['utility'][i]) else None,
                                 visible_hypotheses=int(np.count_nonzero(data['q'][i])),
                                 covered_mass=float(instance.belief.mass[data['q'][i] > 0].sum()))
                            for i in range(len(instance.candidates.poses))])) + '\n')
    sys.setprofile(profile)
