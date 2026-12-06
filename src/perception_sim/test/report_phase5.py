"""Render Phase 5 evidence from saved traces, without launching ROS nodes."""
import argparse
from collections import Counter
import csv
from dataclasses import replace
import json
import math
from pathlib import Path
from statistics import median

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import ListedColormap

from diagnose_phase4c import PACKAGE, audit as audit_geometry
from run_phase5 import CALIBRATION, HOLDOUT
from perception_sim.navigation import Grid, Planner
from perception_sim.search_geometry import DetectionModel, Intrinsics, Scene
from perception_sim.residential_target import ENHANCED_PRESETS, pose
from perception_sim.viewpoint_search import Candidates


LABELS = {'fixed': 'Fixed route', 'nearest': 'Nearest unvisited', 'nbv': 'Bayesian NBV'}
COLORS = {'fixed': '#7791ab', 'nearest': '#ca7036', 'nbv': '#137c74'}



def read_jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def csv_out(path, rows):
    if rows:
        keys = list(dict.fromkeys(key for row in rows for key in row))
        with path.open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=keys)
            writer.writeheader()
            writer.writerows(rows)


def preflight():
    scene = Scene.load(PACKAGE / 'worlds/enhanced_residential.sdf')
    grid = Grid.load(PACKAGE / 'maps/enhanced_residential.yaml')
    candidates = Candidates.sample(Planner(grid))
    eligible = np.ones(len(candidates.poses), dtype=bool)
    camera = Intrinsics(228.503681, 228.503681, 160, 120, 320, 240)
    for name, target, start, category in HOLDOUT:
        row = audit_geometry(target, scene, candidates, eligible, camera)
        assert row['supporting_boxes'] and not row['collision_box_overlaps'], name
        yield dict(scenario=name, target=target, start=start, category=category, **{
            key: row[key] for key in ('ground_height_m', 'supporting_boxes', 'collision_box_overlaps')
        })


def calibration_data(root):
    scene = Scene.load(PACKAGE / 'worlds/enhanced_residential.sdf')
    camera = Intrinsics(228.503681, 228.503681, 160, 120, 320, 240)
    model = DetectionModel()
    result = []
    for group, (placement, _) in CALIBRATION.items():
        path = root / group / 'probes.json'
        if not path.exists():
            continue
        x, y, z, _, _, yaw = pose(placement, '', ENHANCED_PRESETS)
        point = np.array([x + .043 * np.cos(yaw), y + .043 * np.sin(yaw), z + .024])
        target = replace(scene, hypotheses=point.reshape(1, 3))
        for station in json.loads(path.read_text()):
            frames = station.get('frames', [])
            row = dict(scene=group, target_yaw_deg=round(math.degrees(yaw)),
                       station=station['index'], goal=station['goal'],
                       navigation=station['navigation'], frame_count=len(frames))
            if frames:
                views = [scene.camera_at(frame['pose']) for frame in frames]
                confidences = [frame['rgb_confidence'] for frame in frames
                               if frame['rgb_confidence'] is not None]
                positives = [frame['capture_s'] for frame in frames
                             if frame['depth_localization_valid'] and frame['rgb_confidence'] >= .35]
                valid = sum(frame['depth_localization_valid'] for frame in frames)
                rays = np.asarray([view[0] - point for view in views])
                relative = (np.arctan2(rays[:, 1], rays[:, 0]) - yaw + np.pi) % (2*np.pi) - np.pi
                elevation = np.arctan2(rays[:, 2], np.linalg.norm(rays[:, :2], axis=1))
                row.update(
                    range_m=median(float(np.linalg.norm(ray)) for ray in rays),
                    marker_relative_azimuth_deg=median(np.degrees(relative)),
                    view_elevation_deg=median(np.degrees(elevation)),
                    original_q=median(float(model.likelihood(target, camera, view)[0]) for view in views),
                    in_fov_samples=median(frame['in_frame'] for frame in frames),
                    geometric_clear_rays=median(frame['clear_box_rays'] for frame in frames),
                    depth_consistent_samples=median(frame['depth_consistent_samples'] for frame in frames),
                    foreground_depth_samples=median(frame['nearer_depth_samples'] for frame in frames),
                    valid_depth_detections=valid, observed_fraction=valid / len(frames),
                    median_confidence=median(confidences) if confidences else None,
                    two_frame_feasible=len(positives) >= 2 and positives[-1] - positives[0] >= .18,
                )
            result.append(row)
    return result


def wilson(k, n):
    p, z = k / n, 1.95996
    center = (p + z*z / (2*n)) / (1 + z*z/n)
    delta = z * math.sqrt(p*(1-p)/n + z*z/(4*n*n)) / (1 + z*z/n)
    return center - delta, center + delta


def paired_stats(pilot):
    scenarios = list(dict.fromkeys(row['scenario'] for row in pilot))
    lookup = {(row['scenario'], row['policy']): row for row in pilot}
    pairs = []
    for comparator in ('fixed', 'nearest'):
        wins, losses, ties = 0, 0, 0
        differences = []
        for scenario in scenarios:
            nbv, other = lookup[(scenario, 'nbv')], lookup[(scenario, comparator)]
            if nbv['success'] and other['success']:
                differences.append(nbv['elapsed_sim_s'] - other['elapsed_sim_s'])
            wins += nbv['success'] and not other['success']
            losses += other['success'] and not nbv['success']
            ties += nbv['success'] == other['success']
        discordant = wins + losses
        p = min(1., 2 * sum(math.comb(discordant, k) for k in range(min(wins, losses) + 1))
                / 2**discordant)
        pairs.append(dict(comparator=comparator, pairs=len(scenarios), nbv_only=wins,
                          comparator_only=losses, ties=ties, exact_sign_p=p,
                          jointly_successful=len(differences),
                          median_paired_sim_s=median(differences) if differences else None))
    return pairs


def save(fig, root, stem):
    for ext in ('png', 'svg'):
        fig.savefig(root / f'{stem}.{ext}', dpi=160, bbox_inches='tight')
    plt.close(fig)


def benchmark_figures(root, pilot):
    fig, ax = plt.subplots(figsize=(6.8, 3.7))
    stats = []
    for i, policy in enumerate(LABELS):
        rows = [row for row in pilot if row['policy'] == policy]
        hits = sum(row['success'] for row in rows)
        p = hits / len(rows)
        lo, hi = wilson(hits, len(rows))
        stats.append(dict(policy=policy, attempts=len(rows), successes=hits,
                          fraction=p, wilson_low=lo, wilson_high=hi))
        ax.bar(i, p, .56, color=COLORS[policy])
        ax.errorbar(i, p, yerr=[[p-lo], [hi-p]], color='#152942', capsize=5)
        ax.annotate(f'{hits}/{len(rows)}', (i, p), xytext=(0,-16 if p >= .2 else 8),
                    textcoords='offset points', ha='center', color='white' if p >= .2 else '#152942')
    ax.set(ylim=(0, 1.04), ylabel='Confirmation rate', xticks=range(3), xticklabels=LABELS.values(),
           title='Held-out searches · target present')
    ax.text(.01, -.20, 'Intervals: nominal 95% Wilson · one trial per policy and configuration',
            transform=ax.transAxes, fontsize=9)
    save(fig, root, '01-success')
    csv_out(root.parent / 'policy-success.csv', stats)

    fig, axes = plt.subplots(1, 2, figsize=(10, 3.7))
    for axis, key, title in zip(axes, ('elapsed_sim_s', 'actual_travel_m'),
                                ('Elapsed simulation time (s)', 'Actual travel (m)')):
        for i, policy in enumerate(LABELS):
            rows = [row for row in pilot if row['policy'] == policy]
            for j, row in enumerate(rows):
                if row[key] is None:
                    continue
                y = i + ((j % 5) - 2) * .055
                axis.scatter(row[key], y, marker='o' if row['success'] else 'x',
                             color=COLORS[policy], s=28)
            confirmed = [row[key] for row in rows if row['success'] and row[key] is not None]
            if confirmed:
                axis.scatter(median(confirmed), i, marker='|', color='black', s=160)
        axis.set(yticks=range(3), yticklabels=LABELS.values(), xlabel=title)
    fig.suptitle(f'Efficiency and failures · n = {len(pilot) // 3} per policy\n'
                 'Circle: confirmed   Cross: ended without confirmation   Bar: median of confirmations',
                 fontsize=12)
    fig.tight_layout()
    save(fig, root, '02-time-and-distance')

    scenarios = list(dict.fromkeys(row['scenario'] for row in pilot))
    lookup = {(row['scenario'], row['policy']): row for row in pilot}
    fig, ax = plt.subplots(figsize=(7, .40 * len(scenarios) + 1.7))
    ax.imshow([[lookup[(scenario, policy)]['success'] for policy in LABELS]
               for scenario in scenarios], cmap=ListedColormap(['#ebedf3', '#98d0bc']), aspect='auto',
              vmin=0, vmax=1)
    for i, scenario in enumerate(scenarios):
        for j, policy in enumerate(LABELS):
            row = lookup[(scenario, policy)]
            ax.text(j, i, f'{"Found" if row["success"] else "Miss"} · {row["attempts"]}',
                    ha='center', va='center', color='#152942')
    ax.set(yticks=range(len(scenarios)), yticklabels=scenarios,
           xticks=range(3), xticklabels=LABELS.values(), title='Paired outcome and viewpoint attempts')
    save(fig, root, '03-paired-outcomes')


def calibration_figure(root, calibrations):
    fig, ax = plt.subplots(figsize=(8.0, 4.1))
    symbols = ('o', '^', 's', 'D')
    for (group, marker) in zip(CALIBRATION, symbols):
        rows = [row for row in calibrations if row['scene'] == group and row.get('in_fov_samples', 0)]
        locations = ax.scatter([row['range_m'] for row in rows],
                               [row['observed_fraction'] for row in rows],
                               marker=marker, label=group, edgecolors='black', linewidths=.8)
        color = locations.get_facecolor()[0]
        locations.set_facecolors([color if row['two_frame_feasible'] else (*color[:3], 0.)
                                  for row in rows])
    ranges = np.linspace(.3, 4.2, 200)
    ax.plot(ranges, .82*np.clip((2.4-ranges)/(2.4-.85), 0., 1.), '--', color='#56677a',
            label='Original model upper bound before size/LOS')
    ax.set(xlabel='Camera-to-marker range (m)', ylabel='Fraction of paired frames localized',
           ylim=(-.07, 1.10), title='Calibration stations · visible samples in camera field of view')
    ax.legend(loc='center right', fontsize=9)
    ax.text(.01, -.22, 'Hollow points did not meet the two-frame threshold. Frames within each station are correlated.',
            transform=ax.transAxes, fontsize=9)
    save(fig, root, '04-detection-range')


def decision_rows(entries):
    output = []
    for run in entries:
        trace = Path(run['directory']) / 'decisions.jsonl'
        if not trace.exists():
            continue
        for row in read_jsonl(trace):
            if row['kind'] in ('decision', 'no_candidate', 'live_retry'):
                output.append(dict(scenario=run['scenario'], policy=run['policy'],
                                   live_constraints=run['live_constraints'],
                                   recover_live=run.get('recover_live', False),
                                   run=str(trace.parent), **{k: v for k, v in row.items() if k != 'policy'}))
    return output


def live_figures(root, bench, live):
    pairs = []
    for scenario in ('east-box', 'two-boxes'):
        for mode in (False, True):
            records = [r for r in live if r['scenario'] == scenario and r['live_constraints'] == mode
                       and r.get('selected_id') is not None]
            if records:
                pairs.append((scenario, mode, records[0]))
    if pairs:
        fig, ax = plt.subplots(figsize=(7.3, 3.8))
        for index, (scene, mode, row) in enumerate(pairs):
            excluded = row['candidate_headings_excluded_by_live']
            ax.bar(index, excluded, color='#137c74' if mode else '#7791ab', width=.56)
            ax.annotate(f'view {row["selected_id"]}', (index, excluded), xytext=(0, 5),
                        textcoords='offset points', ha='center')
        ax.set(xticks=range(len(pairs)), xticklabels=[f'{s}\n{"live" if m else "static"}' for s,m,_ in pairs],
               ylabel='Candidate headings excluded', title='Unexpected fixtures · first dispatched decision')
        ax.margins(y=.25)
        save(fig, root, '05-live-exclusions')
    labels = ('Held-out · normal scene', 'Fixture · static scoring', 'Fixture · live scoring')
    timings = [[r['planning_ms'] for r in group if r.get('selected_id') is not None]
               for group in (bench, [r for r in live if not r['live_constraints']],
                              [r for r in live if r['live_constraints'] and 'box' in r['scenario']])]
    series = [(label, values) for label, values in zip(labels, timings) if values]
    if series:
        fig, ax = plt.subplots(figsize=(8.0, 3.8))
        ax.boxplot([values for _, values in series],
                   labels=[f'{label}\nn = {len(values)}' for label, values in series], showfliers=True)
        ax.set(ylabel='Decision latency (ms)', title='Dispatched decisions · wall-clock latency')
        save(fig, root, '06-decision-latency')


def evidence_figures(root, demos, live):
    success = next((row for row in demos if row['success']), None)
    failure = next((row for row in live if row['termination'] == 'no_reachable_view'), None)
    if success:
        run = Path(success['directory'])
        rows = read_jsonl(run / 'decisions.jsonl')
        track = json.loads((run / 'truth-track.json').read_text())
        observations = [row for row in rows if row['kind'] == 'result']
        begin = next(row['sim_s'] for row in rows if row['kind'] == 'decision')
        end = next(row['sim_s'] for row in rows if row['kind'] == 'finished')
        trajectory = np.asarray([xy for stamp, xy in track if begin <= stamp <= end])
        fig, (belief, axis) = plt.subplots(1, 2, figsize=(9.3, 4.0))
        belief.plot(range(1, 1+len(observations)), [row['entropy_after'] for row in observations],
                    color='#137c74', marker='o')
        belief.axhline(observations[0]['entropy_before'], color='#646f82', linestyle='--', label='Prior')
        belief.set(xlabel='Observation attempt', ylabel='Entropy (nats)', title='Belief evolution')
        belief.legend(loc='lower left')
        grid = Grid.load(PACKAGE / 'maps/enhanced_residential.yaml')
        ymax, xmax = np.asarray(grid.occupied.shape) * grid.resolution
        x, y = grid.origin
        axis.imshow(grid.occupied, cmap=ListedColormap(['#f5f5f5','#687582']), origin='lower',
                    extent=(x, x+xmax, y, y+ymax))
        if len(trajectory):
            axis.plot(*trajectory.T, color='#1b72b2', linewidth=2.6, label='Gazebo evaluation track')
        for row in observations:
            if row.get('selected_id') is not None:
                px, py, yaw = row['selected_pose']
                axis.arrow(px, py, .35*np.cos(yaw), .35*np.sin(yaw), width=.019,
                           color='#cb7337', length_includes_head=True)
        confirmed = next((row.get('observed_position') for row in reversed(observations)
                          if row['observation'] == 'confirmed'), None)
        if confirmed:
            axis.scatter(*confirmed[:2], color='#b52d71', s=50, label='Confirmed estimate')
        axis.set(xlabel='Map x (m)', ylabel='Map y (m)', title='Trajectory and selected headings')
        axis.legend(loc='lower left', fontsize=8)
        fig.tight_layout()
        save(fig, root, '07-belief-and-trajectory')
        csv_out(root.parent / 'demo-entropy.csv', observations)
        csv_out(root.parent / 'demo-trajectory.csv',
                [dict(sim_s=stamp, x_m=xy[0], y_m=xy[1]) for stamp, xy in track if begin <= stamp <= end])

    if success and failure:
        paths = [list(Path(success['directory']).glob('view-*-confirmed.png')),
                 list(Path(failure['directory']).glob('view-*-negative.png'))]
        if all(paths):
            fig, axes = plt.subplots(1, 2, figsize=(8.0, 3.55))
            for axis, images, title in zip(axes, paths, ('Coffee-table target confirmed',
                                                         'Fixture: no reachable view')):
                axis.imshow(plt.imread(images[0]))
                axis.set_title(title)
                axis.axis('off')
            fig.suptitle('Representative raw RGB · evaluation captures', fontsize=11)
            save(fig, root, '08-success-and-failure')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    root = args.root
    figures = root / 'figures'
    figures.mkdir(exist_ok=True)
    csv_out(root / 'preflight.csv', list(preflight()))
    calibration = calibration_data(root / 'calibration')
    csv_out(root / 'calibration.csv', calibration)
    if calibration:
        calibration_figure(figures, calibration)
    runs = {}
    for suite in ('benchmark', 'demo', 'live'):
        path = root / suite / 'summary.jsonl'
        runs[suite] = read_jsonl(path) if path.exists() else []
        csv_out(root / f'{suite}.csv', runs[suite])
    target_rows = [row for row in runs['benchmark'] if row['target'] != 'none']
    groups = Counter(row['scenario'] for row in target_rows if row['termination'] != 'incomplete')
    complete = [row for row in target_rows if groups[row['scenario']] == 3]
    if complete:
        benchmark_figures(figures, complete)
        csv_out(root / 'paired.csv', paired_stats(complete))
    benchmark, live = (decision_rows(runs[key]) for key in ('benchmark', 'live'))
    csv_out(root / 'decisions.csv', benchmark + live)
    live_figures(figures, benchmark, live)
    evidence_figures(figures, runs['demo'], runs['live'])


if __name__ == '__main__':
    main()
