"""Run the original B14 held-out manifest against the frozen release."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import fcntl
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time

BUNDLE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get('B14_OUTPUT', './artifacts/b14-frozen-300s')).resolve()
RELEASE = BUNDLE.parents[2]
EVAL = RELEASE / 'src/perception_sim/test'
OVERLAY = Path(os.environ.get('B14_OVERLAY', RELEASE / 'install')).resolve()
ORIGINAL = BUNDLE / 'original-manifest.json'
CONFIG = dict(environment='b14', start='default', max_views=48, sim_seconds=300.0,
              max_seconds=540.0, goal_timeout=125.0, travel_weight=.0008,
              turn_equivalent=.20, outside_prior=.15, detection_peak=.82,
              detection_full_range=.85, detection_max_range=2.40,
              detection_min_pixels=2.0, detection_full_pixels=12.0,
              observe=True, blocked_door=False, fixed_coverage=True,
              update_belief=True, live_constraints=True, live_navigation=True,
              adaptive_replan=True, recover_live=True, opportunistic_detection=True,
              contact_audit=True, autostart=True, gui=False, rviz=False)
WALL_LIMIT = 590.0


def sha(file):
    return hashlib.sha256(file.read_bytes()).hexdigest()


def write(path, content):
    tmp = path.with_suffix(path.suffix + '.new')
    with tmp.open('w', newline='') as file:
        file.write(content)
        file.flush()
        os.fsync(file.fileno())
    tmp.replace(path)


def freeze():
    ROOT.mkdir(parents=True, exist_ok=True)
    historical = json.loads(ORIGINAL.read_text())
    scenarios = historical['scenarios']
    assert len(scenarios) == 20
    assert sorted(s['level'] for s in scenarios) == [v for v in range(4) for _ in range(5)]
    assert all(set(s['order']) == {'fixed', 'nearest', 'nbv'} and len(s['order']) == 3 for s in scenarios)
    originals = ROOT/'original-manifest.json'
    if originals.exists():
        assert originals.read_bytes() == ORIGINAL.read_bytes()
    else:
        shutil.copyfile(ORIGINAL, originals)
    # Trust the validated staged overlay and verify the implemented modules
    # and packaged content match the release before invoking the simulator.
    source = {}
    for file in sorted((RELEASE/'src').rglob('*')):
        if not file.is_file() or '__pycache__' in file.parts:
            continue
        source[str(file.relative_to(RELEASE))] = sha(file)
        relative = file.relative_to(RELEASE/'src')
        pkg, section = relative.parts[:2]
        if pkg == 'perception_sim' and section in {'maps', 'models', 'worlds', 'launch', 'config'}:
            installed = OVERLAY/pkg/'share'/relative
        elif pkg == 'perception_sim' and section == 'scripts':
            installed = OVERLAY/pkg/'lib'/pkg/file.name
        elif pkg == 'perception_sim' and section == 'perception_sim':
            installed = OVERLAY/pkg/'lib/python3.12/site-packages'/Path(*relative.parts[1:])
        else:
            continue
        assert sha(installed) == sha(file), (file, installed)
    manifest = dict(protocol='b14-release-heldout-300s', original_sha256=sha(ORIGINAL),
                    config=CONFIG, evaluator_wall_limit=WALL_LIMIT,
                    workers=4, domain_base=100, runner_sha256=sha(BUNDLE/'batch.original.py'),
                    source_sha256=source, scenarios=scenarios,
                    evaluation='Original explicit target pose plus original deterministic clutter seed; fixed order per scenario; no injected fixtures')
    assert manifest == json.loads((BUNDLE/'manifest.json').read_text()), 'Protocol or source differs'
    write(ROOT/'portable-runner.json', json.dumps(dict(
        original_runner_sha256=manifest['runner_sha256'], portable_runner_sha256=sha(Path(__file__)),
        overlay=str(OVERLAY),
    ), indent=2)+'\n')
    frozen = ROOT/'manifest.json'
    data = json.dumps(manifest, indent=2) + '\n'
    if frozen.exists():
        assert frozen.read_text() == data, 'Frozen protocol or source differs'
    else:
        write(frozen, data)
    return manifest


def read_lines(path):
    if not path.exists():
        return []
    return [json.loads(line) for line in path.read_text().splitlines(keepends=True)
            if line.endswith('\n')]


def trial(manifest, scenario, index, policy, out):
    sys.path.insert(0, str(EVAL))
    from run_phase4c import run
    from run_multiroom import room_visits
    from phase4c_metrics import summarize

    config = manifest['config']
    opts = {k: v for k, v in config.items() if k not in
            {'target', 'policy', 'environment', 'start', 'max_views', 'sim_seconds',
             'travel_weight', 'live_constraints', 'autostart', 'gui', 'rviz'}}
    opts.update(clutter_level=scenario['level'], clutter_seed=scenario['clutter_seed'],
                adaptive_event_log=str(out/'plans.jsonl'))
    args = tuple(f'{k}:={str(v).lower() if isinstance(v, bool) else v}' for k, v in opts.items())
    os.environ.update(NBV_AUDIT_REAL_GZ=shutil.which('gz'), NBV_AUDIT_SEED=str(scenario['gazebo_seed']),
                      PATH=f'{EVAL / "leakage_audit_hook/bin"}:{os.environ["PATH"]}',
                      PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION='python')
    start = time.monotonic()
    spec = (scenario['id'], scenario['target'], policy, config['max_views'],
            config['travel_weight'], config['live_constraints'], False)
    # If interrupted after an adjudicated terminal observation, salvage it.
    existing = out.exists()
    if existing:
        rows = read_lines(out/'decisions.jsonl')
        if not any(r['kind'] == 'finished' for r in rows):
            out.rename(out.with_name(out.name + f'.interrupted-{time.time_ns()}'))
            existing = False
    if not existing:
        result = run(out, spec, manifest['domain_base'] + index, WALL_LIMIT,
                     start_pose=config['start'], sim_seconds=config['sim_seconds'],
                     environment=config['environment'], collect_tail=('--resources','--contacts','--adaptive'),
                     launch_tail=args)
    elif (out/'metrics.json').exists():
        result = json.loads((out/'metrics.json').read_text())
    else:
        meta = json.loads((out/'metadata.json').read_text())
        truth = out/'truth-track.json'
        result = summarize(rows, json.loads(truth.read_text()) if truth.exists() else [],
                           **{'reference': meta['reference_marker_m']}, **meta,
                           wall_runtime_s=None, evaluator_exit=None, recovered_terminal_trace=True)
    decisions = read_lines(out/'decisions.jsonl')
    plans = read_lines(out/'plans.jsonl')
    contacts = out/'contacts.json'
    pairs = json.loads(contacts.read_text())['collision_pairs'] if contacts.exists() else {}
    non_floor = {k:v for k,v in pairs.items() if not k.startswith('floor::body::')}
    result.update(scenario=scenario['id'], policy=policy, level=scenario['level'],
                  seed=scenario['gazebo_seed'], target_seed=scenario['target_seed'],
                  clutter_seed=scenario['clutter_seed'], observability=scenario['difficulty'],
                  geometric_views=scenario['geometric_views'], target_room=scenario['target_room'],
                  valid_observations=sum(r.get('observation') in ('negative','confirmed')
                                         for r in decisions if r['kind']=='result'),
                  invalid_observations=sum(r.get('observation')=='invalid'
                                           for r in decisions if r['kind']=='result'),
                  invalid_retries=sum(r['kind']=='observation_retry' for r in decisions),
                  same_goal_replans=sum(r['event']=='path_replanned' for r in plans),
                  viewpoint_reselections=sum(r['kind']=='obstacle_viewpoint_reselection' for r in decisions),
                  non_floor_contact_samples=sum(non_floor.values()) if pairs else None,
                  non_floor_contact_pairs=len(non_floor) if pairs else None,
                  room_sequence=room_visits(out),
                  time_to_confirmation_s=result.get('elapsed_sim_s') if result['success'] else None,
                  raw_directory=str(out.relative_to(ROOT)))
    failures = [r.get('navigation_reason','unspecified') for r in decisions
                if r.get('kind')=='result' and r.get('navigation') in ('failed','rejected')]
    result.update(navigation_failures=len(failures), navigation_failure_reasons=failures)
    for name in ('resources','localization'):
        p = out/f'{name}.json'
        if p.exists():
            result.update({k:v for k,v in json.loads(p.read_text()).items() if k not in ('start','end')})
    if result['termination']=='incomplete':
        result['termination'] = 'infrastructure_incomplete'
    result['batch_child_wall_s'] = time.monotonic() - start
    write(out/'result.json', json.dumps(result, indent=2) + '\n')


def consolidate():
    rows = [json.loads(p.read_text()) for p in sorted((ROOT/'trials').glob('*/result.json'))]
    if rows:
        import io
        buf = io.StringIO()
        writer = csv.DictWriter(buf, list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)
        write(ROOT/'results.csv', buf.getvalue())
        write(ROOT/'results.jsonl', ''.join(json.dumps(r)+'\n' for r in rows))
    return len(rows)


def scenario_worker(manifest, index):
    scenario = manifest['scenarios'][index]
    for policy in scenario['order']:
        key = f'{scenario["id"]}-{policy}'
        out = ROOT/'trials'/key
        if (out/'result.json').exists():
            continue
        log = ROOT/'workers'/f'{key}.log'
        with log.open('a') as file:
            proc = subprocess.run([sys.executable, __file__, '--trial', str(index), policy],
                                  cwd=RELEASE, stdout=file, stderr=subprocess.STDOUT)
        if not (out/'result.json').exists():
            out.mkdir(exist_ok=True)
            write(out/'result.json', json.dumps(dict(scenario=scenario['id'], policy=policy,
                  level=scenario['level'], seed=scenario['gazebo_seed'], success=False,
                  observability=scenario['difficulty'], termination='worker_error', exit=proc.returncode,
                  raw_directory=str(out.relative_to(ROOT))))+'\n')
        with (ROOT/'summary.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            count = consolidate()
            result = json.loads((out/'result.json').read_text())
            print(f'{count:02d}/60 {key} {result["termination"]}', flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--freeze', action='store_true')
    parser.add_argument('--trial', nargs=2)
    args = parser.parse_args()
    os.environ['B14_OUTPUT'] = str(ROOT)
    os.environ['B14_OVERLAY'] = str(OVERLAY)
    if args.trial:
        index, policy = int(args.trial[0]), args.trial[1]
        manifest = json.loads((ROOT/'manifest.json').read_text())
        scenario = manifest['scenarios'][index]
        trial(manifest, scenario, index, policy, ROOT/'trials'/f'{scenario["id"]}-{policy}')
        return
    manifest = freeze()
    if args.freeze:
        return
    for path in ('trials','workers'):
        (ROOT/path).mkdir(exist_ok=True)
    with (ROOT/'batch.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        consolidate()
        with ThreadPoolExecutor(max_workers=manifest['workers']) as executor:
            list(executor.map(lambda i: scenario_worker(manifest, i), range(len(manifest['scenarios']))))
        assert consolidate() == 60


if __name__ == '__main__':
    main()
