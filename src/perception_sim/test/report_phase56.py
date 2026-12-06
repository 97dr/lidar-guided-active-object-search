"""Reduce completed Phase 5.6 trials without mixing missing runs with failures."""
import argparse
from collections import Counter
from itertools import combinations
import math
import json
from pathlib import Path
from statistics import median

import matplotlib.pyplot as plt
import numpy as np


def subplots(rows, destination):
    policies = tuple(dict.fromkeys(row.get('condition', row['policy']) for row in rows))
    levels = sorted({row['level'] for row in rows})
    figure, axes = plt.subplots(2, 2, figsize=(10, 7), layout='constrained')
    measures = (('Success rate', 'success'), ('Elapsed simulation time (s), all runs', 'elapsed_sim_s'),
                ('Travel distance (m), all runs', 'actual_travel_m'),
                ('Median decision latency per trial (ms)', 'median_decision_ms'))
    for axis, (label, measure) in zip(axes.flat, measures):
        for policy_index, policy in enumerate(policies):
            values = [[row[measure] for row in rows if row.get('condition', row['policy']) == policy
                       and row['level'] == level and row.get(measure) is not None] for level in levels]
            ys = [(sum(v) / len(v) if measure == 'success' else median(v)) if v else np.nan for v in values]
            axis.plot(levels, ys, marker='o', label=policy)
            if measure == 'success':
                for level, v, y in zip(levels, values, ys):
                    if v:
                        axis.annotate(f'{sum(v)}/{len(v)}', (level, y), xytext=(12 * (policy_index - (len(policies) - 1) / 2), 5),
                                      ha='center',
                                      textcoords='offset points', fontsize=8)
        axis.set(xlabel='Clutter level', ylabel=label, xticks=levels)
        axis.grid(alpha=.25)
    axes[0, 0].set_ylim(-.08, 1.15)
    axes[0, 0].legend(loc='best')
    figure.suptitle(f'Environment B14 • {destination.name} • {len(rows)} completed trials')
    for extension in ('png', 'svg'):
        figure.savefig(destination / f'metrics.{extension}', dpi=170)
    plt.close(figure)


def paired_figure(rows, root):
    conditions = tuple(dict.fromkeys(row.get('condition', row['policy']) for row in rows))
    cases = sorted({row['scenario'] for row in rows})
    outcomes = np.full((len(cases), len(conditions)), np.nan)
    labels = {}
    for row in rows:
        case, condition = row['scenario'], row.get('condition', row['policy'])
        outcomes[cases.index(case), conditions.index(condition)] = row['success']
        if row.get('difficulty'):
            labels[case] = row['difficulty'].replace('lattice_unobservable', 'lattice unobservable')
    figure, axis = plt.subplots(figsize=(7, max(3, .37 * len(cases) + 1.7)), layout='constrained')
    from matplotlib.colors import ListedColormap
    axis.imshow(outcomes, cmap=ListedColormap(('#e6e9ef', '#237f73')), vmin=0, vmax=1, aspect='auto')
    axis.set_xticks(range(len(conditions)), [label.replace('-', ' ').title() for label in conditions])
    axis.set_yticks(range(len(cases)), [f'{case} · {labels[case]}' if case in labels else case for case in cases])
    axis.set(title='Paired search outcomes', xlabel='Search policy or condition')
    for y, case in enumerate(cases):
        for x in range(len(conditions)):
            value = outcomes[y, x]
            text = ('Confirmed' if value else 'Ended without confirmation') if np.isfinite(value) else 'Missing'
            axis.text(x, y, text, ha='center', va='center', fontsize=8,
                      color='white' if value == 1 else '#292d3b')
    for extension in ('png', 'svg'):
        figure.savefig(root / f'paired-outcomes.{extension}', dpi=170)
    plt.close(figure)


def live_figure(rows, root):
    conditions = tuple(dict.fromkeys(row.get('condition', row['policy']) for row in rows))
    if not {'static', 'live'}.issubset(conditions):
        return
    cases = sorted({row['scenario'] for row in rows})
    figure, axes = plt.subplots(1, 2, figsize=(9, 4), layout='constrained')
    for index, condition in enumerate(('static', 'live')):
        maximum, changes = [], []
        for case in cases:
            trace = root / f'{case}-{condition}' / 'decisions.jsonl'
            events = [json.loads(line) for line in trace.read_text().splitlines()] if trace.exists() else []
            dispatched = [row for row in events if row['kind'] == 'decision'
                          and row.get('selected_id') is not None]
            excluded = [row.get('candidate_headings_excluded_by_live', 0) for row in dispatched]
            excluded.extend(row.get('excluded_by_live', 0) for row in events if row['kind'] == 'no_candidate')
            maximum.append(max(excluded, default=0) if events else np.nan)
            changes.append(sum(row.get('best_without_live_evidence') is not None
                               and row['best_without_live_evidence'] != row['selected_id']
                               for row in dispatched) if events else np.nan)
        positions = np.arange(len(cases)) + (index - .5) * .35
        axes[0].bar(positions, maximum, .35, label=condition)
        axes[1].bar(positions, changes, .35, label=condition)
    for axis, label in zip(axes, ('Peak excluded headings', 'Dispatches differing from static score')):
        axis.set(xticks=np.arange(len(cases)), xticklabels=cases, ylabel=label)
        axis.grid(axis='y', alpha=.25)
    axes[0].legend()
    for extension in ('png', 'svg'):
        figure.savefig(root / f'live-decisions.{extension}', dpi=170)
    plt.close(figure)


def trajectory(root, trial_name):
    trial = root / trial_name
    track = json.loads((trial / 'truth-track.json').read_text())
    points = np.array([xy for _, xy in track])
    decisions = [json.loads(row) for row in (trial / 'decisions.jsonl').read_text().splitlines()]
    dispatches = [decision for decision in decisions
                  if decision['kind'] == 'decision' and decision.get('selected_id') is not None]
    figure, axis = plt.subplots(figsize=(8, 6), layout='constrained')
    from perception_sim.navigation import Grid
    grid = Grid.load(Path(__file__).resolve().parents[1] / 'maps/multiroom14_collision.yaml')
    height, width = grid.occupied.shape
    left, bottom = grid.origin
    axis.imshow(grid.occupied, origin='lower', cmap='Greys', alpha=.34,
                extent=(left, left + width*grid.resolution, bottom, bottom + height*grid.resolution))
    if len(points):
        axis.plot(*points.T, color='#177e89', label='Gazebo rover track')
        axis.scatter(*points[0], marker='s', color='#177e89', label='Start')
    for decision in dispatches:
        x, y, heading = decision['selected_pose']
        axis.quiver(x, y, math.cos(heading), math.sin(heading), angles='xy',
                    scale_units='xy', scale=2.5, color='#d1495b')
        axis.annotate(str(decision['decision']), (x, y), fontsize=8)
    axis.set(title=f'Environment B14 · {trial_name}', xlabel='Map x (m)', ylabel='Map y (m)',
             xlim=(-7.2, 7.2), ylim=(-5.2, 5.2), aspect='equal')
    axis.grid(alpha=.25)
    if len(points):
        axis.legend()
    for extension in ('png', 'svg'):
        figure.savefig(root / f'trajectory.{extension}', dpi=170)
    plt.close(figure)


def wilson95(success, total):
    p = success / total
    z = 1.959964
    divisor = 1 + z*z / total
    midpoint = (p + z*z / (2*total)) / divisor
    margin = z * math.sqrt((p*(1-p) + z*z/(4*total)) / total) / divisor
    return [max(0., midpoint - margin), min(1., midpoint + margin)]


def reduce(root):
    rows = [json.loads(row) for row in (root / 'results.jsonl').read_text().splitlines()]
    incomplete = [row for row in rows if row['termination'] == 'incomplete']
    complete = [row for row in rows if row['termination'] != 'incomplete']
    groups = {}
    for row in complete:
        groups.setdefault(row.get('condition', row['policy']), []).append(row)
    report = {}
    for name, trials in groups.items():
        success = [row for row in trials if row['success']]
        report[name] = dict(trials=len(trials), successes=len(success),
                            wilson95=wilson95(len(success), len(trials)),
                            terminations=dict(Counter(row['termination'] for row in trials)),
                            all_runs={}, successful_only={})
        for population, output in ((trials, 'all_runs'), (success, 'successful_only')):
            for key in ('elapsed_sim_s', 'actual_travel_m', 'median_decision_ms',
                        'real_time_factor', 'peak_rss_kib', 'wall_runtime_s'):
                entries = [row[key] for row in population if row.get(key) is not None]
                report[name][output][key] = dict(n=len(entries), median=median(entries) if entries else None)
    pairs = {}
    for row in rows:
        pairs.setdefault(row['scenario'], {})[row.get('condition', row['policy'])] = {
            key: row.get(key) for key in ('success', 'elapsed_sim_s', 'actual_travel_m', 'termination')
        }
    differences = {}
    for left, right in combinations(groups, 2):
        matched = [(case[left], case[right]) for case in pairs.values()
                   if left in case and right in case
                   and all(case[name]['termination'] != 'incomplete' for name in (left, right))]
        differences[f'{left} versus {right}'] = dict(
            pairs=len(matched), left_only=sum(a['success'] and not b['success'] for a, b in matched),
            right_only=sum(b['success'] and not a['success'] for a, b in matched))
    with (root / 'summary.json').open('w') as stream:
        json.dump(dict(groups=report, pairs=pairs, paired_success=differences, incomplete=len(incomplete)), stream, indent=2)
    if complete:
        subplots(complete, root)
        paired_figure(complete, root)
        live_figure(complete, root)


def coverage(root):
    """Evaluate room access using a private raster with manifest clutter boxes overlaid."""
    from dataclasses import replace

    from scipy.ndimage import label
    from perception_sim.navigation import Grid, Planner
    from perception_sim.randomized_apartment import ROOMS, Scene, room
    from perception_sim.viewpoint_search import Candidates

    package = Path(__file__).resolve().parents[1]
    grid = Grid.load(package / 'maps/multiroom14_collision.yaml')
    prior = Scene.load(package / 'worlds/multiroom14_residential.sdf')
    candidates = Candidates.sample(Planner(grid), .85)
    yy, xx = np.indices(grid.occupied.shape)
    px = grid.origin[0] + (xx + .5) * grid.resolution
    py = grid.origin[1] + (yy + .5) * grid.resolution
    station_rooms = [room(x, y) for x, y in candidates.poses[::8, :2]]
    search_start = grid.index((-.1, 0.))
    manifest = json.loads((root / 'manifest.json').read_text())
    report = []
    for scenario in manifest['scenarios']:
        occupied = grid.occupied.copy()
        for _, (x, y), (dx, dy, _), _ in scenario['clutter']:
            occupied |= ((np.abs(px - x) <= (dx + grid.resolution) / 2)
                         & (np.abs(py - y) <= (dy + grid.resolution) / 2))
        fixture_grid = replace(grid, occupied=occupied)
        planner = Planner(fixture_grid)
        components, _ = label(planner.clearance >= planner.radius)
        component = components[search_start[1], search_start[0]]
        reachable = (components[candidates.cells[:, 1], candidates.cells[:, 0]] == component) & bool(component)
        room_counts = {name: int(sum(ok and label_ == name for ok, label_ in zip(reachable, station_rooms)))
                       for name in ROOMS}
        x, y, z, _ = map(float, scenario['target'].split(','))
        nearest = np.linalg.norm(prior.hypotheses - (x, y, z + .024), axis=1)
        report.append(dict(scenario=scenario['id'], level=scenario['level'], room_stations=room_counts,
                           reachable_stations=int(reachable.sum()),
                           nearest_hypothesis_center_m=float(nearest.min())))
    (root / 'geometric-coverage.json').write_text(json.dumps(report, indent=2))


def audit(root):
    scores, evidence = [], []
    for path in sorted(root.glob('run-*')):
        first = json.loads((path / 'score-inputs.jsonl').read_text().splitlines()[0])
        params = json.loads((path / 'coordinator-parameters.json').read_text())
        graph = json.loads((path / 'graph.json').read_text())
        assert set(params).isdisjoint(('target', 'target_seed', 'target_room', 'clutter_seed',
                                       'clutter_level', 'blocked_door'))
        assert not any(topic.startswith(('/world/', '/model/'))
                       for node in graph.values() for topic, _ in node['inputs'])
        scores.append(first)
        evidence.append({key: first[key] for key in ('prior_sha256', 'cache_sha256',
                         'candidates_sha256', 'posterior_sha256', 'live_hits', 'selected', 'top10')})
    assert len(scores) == 3
    for name in ('prior_sha256', 'cache_sha256', 'candidates_sha256'):
        assert len({row[name] for row in scores}) == 1
    assert scores[0]['top10'] == scores[1]['top10']
    ranking = {}
    for weight in (.0008, .0015, .006, .012):
        rows = [row for row in scores[0]['scored'] if row['path_cost_m'] is not None]
        ordered = sorted(rows, key=lambda row: (
            -(row['expected_detection'] - weight * (row['path_cost_m'] + row['turn_equivalent_m'])),
            row['turn_equivalent_m'], row['id']))
        ranking[str(weight)] = ordered[:5]
    (root / 'summary.json').write_text(json.dumps(dict(evidence=evidence, weight_sweep=ranking), indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    parser.add_argument('--isolation', action='store_true')
    parser.add_argument('--trajectory')
    parser.add_argument('--coverage', action='store_true')
    args = parser.parse_args()
    if args.coverage:
        coverage(args.root)
    elif args.trajectory:
        trajectory(args.root, args.trajectory)
    else:
        (audit if args.isolation else reduce)(args.root)
