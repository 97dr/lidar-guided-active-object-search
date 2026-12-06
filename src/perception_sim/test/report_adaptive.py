"""Reduce and render measured active-replanning runs."""
import argparse
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from perception_sim.navigation import BODY_RADIUS, Grid


def read_rows(file):
    return [json.loads(line) for line in file.read_text().splitlines()]


def event(rows, name, goal=None):
    return next((row for row in rows if row['event'] == name
                 and (goal is None or row['goal_id'] == goal)), {})


def reduce(folder):
    proto = json.loads((folder/'protocol.json').read_text())
    case = proto['scenario']
    nav = read_rows(folder/'navigation.jsonl')
    records = read_rows(folder/'decisions.jsonl')
    terminal = next((row for row in records if row['kind'] == 'finished'), {})
    choices = [row for row in records if row['kind'] == 'decision' and row['selected_id'] is not None]
    results = [row for row in records if row['kind'] == 'result' and row['selected_id'] is not None]
    first, successor = (choices + [{}, {}])[:2]
    initial = event(nav, 'path_dispatched', 1)
    updated = event(nav, 'path_replanned', 1)
    rejected = event(nav, 'viewpoint_unreachable', 1)
    next_path = event(nav, 'path_dispatched', 2)
    detection = event(nav, 'obstacle_detected', 1)
    stop, rest = event(nav, 'stop_requested', 1), event(nav, 'actual_stop', 1)
    track = np.array([(t, *xy) for t, xy in json.loads((folder/'truth-track.json').read_text())])
    contacts = json.loads((folder/'contacts.json').read_text())
    fixture_contacts = sum(count for pair, count in contacts['collision_pairs'].items() if 'phase5_near_gate' in pair)
    other_contacts = sum(count for pair, count in contacts['collision_pairs'].items() if 'floor::' not in pair)
    bounds = None
    clearance, distance_on_stop = None, None
    if case != 'a' and len(track):
        center, half = {'c': ([-4.225, 2.025], [.275, .21]),
                        'near': ([-.78, .10], [.115, .235])}.get(case, ([-3.5, .925], [.525, .225]))
        bounds = (center, half)
        fixture_file = folder/'fixture-event.json'
        if fixture_file.exists():
            after = json.loads(fixture_file.read_text())['trigger_sim_s']
            removal = folder/'fixture-removed.json'
            before = json.loads(removal.read_text())['clock_s'] if removal.exists() else float('inf')
            samples = track[(track[:, 0] >= after) & (track[:, 0] <= before)]
            clearance_values = np.linalg.norm(np.maximum(np.abs(samples[:, 1:] - center) - half, 0.), axis=1)
            clearance = float(clearance_values.min() - BODY_RADIUS) if len(samples) else None
            if stop and rest:
                at = [np.interp(stamp, track[:, 0], track[:, 1:][:, i])
                      for stamp in (stop['sim_s'], rest['sim_s']) for i in range(2)]
                distance_on_stop = float(np.linalg.norm(np.array(at[:2])-at[2:]))
    row = dict(run=folder.name, scenario=case, scoring=proto['scoring'], seed=proto['seed'],
               obstacle_s=detection.get('sim_s'), stop_request_s=stop.get('sim_s'), actual_stop_s=rest.get('sim_s'),
               stop_displacement_m=distance_on_stop, min_footprint_circle_clearance_m=clearance,
               contact_messages=sum(contacts['messages'].values()), fixture_contact_pairs=fixture_contacts,
               nonfloor_contact_pairs=other_contacts,
               same_goal_replanned=bool(updated), viewpoint_unreachable=bool(rejected),
               replan_ms=(updated or rejected).get('planning_ms'), replanned_s=updated.get('sim_s'),
               rejected_s=rejected.get('sim_s'),
               original_path_m=initial.get('path_length_m'), updated_path_m=updated.get('path_length_m'),
               replacement_path_m=next_path.get('path_length_m') if results and results[0]['navigation'] != 'succeeded' else None,
               initial_view=first.get('selected_id'), next_view=successor.get('selected_id'),
               first_navigation=results[0]['navigation'] if results else None,
               next_navigation=results[1]['navigation'] if len(results) > 1 else None,
               excluded_candidates=successor.get('candidate_headings_excluded_by_live'),
               static_best_after=successor.get('best_without_live_evidence'),
               expected_before=first.get('expected_detection'), expected_after=successor.get('expected_detection'),
               cost_before=first.get('travel_m'), cost_after=successor.get('travel_m'),
               utility_before=first.get('utility'), utility_after=successor.get('utility'),
               final_search=terminal.get('outcome'), elapsed_s=terminal.get('elapsed_sim_s'))
    return row, (initial, updated, next_path, track, bounds, first, successor, detection, rejected)


def plot(root, example, name, display):
    row, (old, replan, later, track, bounds, first, successor, detection, rejected) = example
    grid = Grid.load(Path(__file__).resolve().parents[1]/'maps/multiroom14_collision.yaml')
    origin = grid.origin
    height, width = grid.occupied.shape
    fig, axis = plt.subplots(figsize=(9, 6), layout='constrained')
    axis.imshow(grid.occupied, origin='lower', cmap='Greys', alpha=.45,
                extent=(origin[0], origin[0]+width*grid.resolution, origin[1], origin[1]+height*grid.resolution))
    for route, label, color, line in [(old, 'Original route', '#d87323', '--'),
            (replan or later, 'Same-goal detour' if replan else 'Replacement goal route', '#138e48', '-')]:
        if route:
            axis.plot(*np.array(route['points']).T, color=color, linestyle=line, linewidth=2.5, label=label)
    if len(track):
        axis.plot(*track[:, 1:].T, color='#427de2', linewidth=1.4, label='Native executed trajectory')
    if bounds:
        center, half = map(np.asarray, bounds)
        axis.add_patch(plt.Rectangle(center-half, *(2*half), color='#d53838', alpha=.62, label='Fixture (evaluator)'))
    if detection:
        axis.scatter(*np.array(detection['hits']).T, c='#e32636', s=18, label='Measured unexpected returns')
    for decision, label, color, symbol in [(first, 'Original viewpoint', '#db7817', 'o'),
                                          (successor, 'Next selected viewpoint', '#1c9e45', '^')]:
        if decision and (decision is first or display == 'viewpoints'):
            x, y, _ = decision['selected_pose']
            axis.scatter(x, y, label=f'{label} {decision["selected_id"]}', c=color, s=65, marker=symbol, zorder=6)
    if rejected and first:
        axis.scatter(*first['selected_pose'][:2], marker='x', s=150, c='#9d1d21', label='Rejected viewpoint', zorder=7)
    axis.set(aspect='equal', xlim=(-7.2, 7.2), ylim=(-5.2, 5.2), xlabel='Map x (m)', ylabel='Map y (m)',
             title=f'B14 • {row["run"]} • {display.capitalize()}')
    axis.legend(loc='upper right', fontsize=8)
    for extension in ('png', 'svg'):
        fig.savefig(root / f'{name}.{extension}', dpi=180)
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    samples = {p.name: reduce(p) for p in sorted(args.root.iterdir())
               if p.is_dir() and all((p/name).exists() for name in
                    ('navigation.jsonl', 'protocol.json', 'truth-track.json', 'contacts.json'))}
    if not samples:
        raise SystemExit('No complete traces')
    rows = [result[0] for result in samples.values()]
    with (args.root/'comparison.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    (args.root/'comparison.jsonl').write_text(''.join(json.dumps(row) + '\n' for row in rows))
    for prefix, kind, name in [('release-B-live', 'paths', 'path-comparison'),
                               ('release-C-live', 'viewpoints', 'viewpoint-comparison')]:
        candidates = [(key, value) for key, value in samples.items() if key.startswith(prefix)]
        if candidates:
            _, example = next((pair for pair in candidates if pair[1][0]['same_goal_replanned']
                                 and pair[1][0]['first_navigation'] == 'succeeded'), candidates[0])
            plot(args.root, example, name, kind)
