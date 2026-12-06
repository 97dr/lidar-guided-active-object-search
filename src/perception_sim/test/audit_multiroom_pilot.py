"""Validate Environment B trial traces and export comparable run metrics."""
import argparse
from collections import Counter
import csv
import json
from pathlib import Path
from statistics import median

from audit_enhanced_layout import PACKAGE
from perception_sim.navigation import Grid, Planner


def jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def evaluate(root):
    protocol = json.loads((root / 'protocol.json').read_text())
    entries = jsonl(root / 'summary.jsonl')
    assert [list((row['scenario'], row['policy'])) for row in entries] == protocol['cases']
    latencies, caches = [], []
    observation_counts = Counter()
    planner = Planner(Grid.load(PACKAGE / 'maps/multiroom_collision.yaml'))
    memories = set()
    prior = set()
    for metrics in entries:
        directory = root / metrics['directory']
        assert metrics['evaluator_exit'] == 0 or (metrics['evaluator_exit'] is None
                                                  and metrics.get('recovered_terminal_trace'))
        assert metrics['termination'] != 'incomplete'
        trace = jsonl(directory / 'decisions.jsonl')
        config = next(row for row in trace if row['kind'] == 'run')
        cache = next(row for row in trace if row['kind'] == 'visibility_cache')
        assert config['max_views'] == protocol['max_views']
        assert config['sim_seconds'] == protocol['sim_seconds']
        assert config['travel_weight'] == protocol['travel_weight']
        assert trace[-1]['kind'] == 'finished'
        decisions = [row for row in trace if row['kind'] == 'decision']
        results = [row for row in trace if row['kind'] == 'result']
        assert len(decisions) == len(results) == metrics['attempts'] <= protocol['max_views']
        assert decisions[0]['selected_id'] is None
        assert decisions[0]['entropy_before'] == config['prior_entropy']
        for row in results:
            status = row['observation']
            observation_counts[status] += 1
            if status == 'negative':
                assert row['outside_after'] >= row['outside_before'] - 1e-12 and row['frames'] >= 3
            elif status in ('invalid', 'unavailable'):
                assert row['entropy_after'] == row['entropy_before']
        graph = json.loads((directory / 'graph.json').read_text())
        inputs = {name for name, _ in graph['inputs']}
        outputs = {name for name, _ in graph['outputs']}
        assert graph['clock_publishers'] == 1
        assert {'/scan', '/navigation/localized_pose', '/target/position'} <= inputs
        assert not any(name.startswith(('/gazebo/', '/world/', '/model/')) for name in inputs)
        assert '/cmd_vel' not in outputs
        metrics['failed_or_rejected_goals'] = sum(row['navigation'] in ('failed', 'rejected') for row in results)
        points = json.loads((directory / 'truth-track.json').read_text())
        start, end = decisions[0]['sim_s'], trace[-1]['sim_s']
        cells = [planner.grid.index(xy) for stamp, xy in points if start <= stamp <= end]
        assert all(0 <= x < planner.width and 0 <= y < planner.height for x, y in cells)
        metrics['min_truth_raster_clearance_m'] = min(
            (float(planner.clearance[y, x]) for x, y in cells), default=None)
        metrics['cancelled_goals'] = sum(row['navigation'] == 'cancelled' for row in results)
        latencies.extend(row['planning_ms'] for row in decisions if row['selected_id'] is not None)
        caches.append(cache['elapsed_ms'])
        prior.add((config['hypotheses'], config['candidates'], config['prior_entropy']))
        memories.add(tuple(config[key] for key in ('graph_bytes', 'hypothesis_bytes', 'belief_bytes'))
                     + (cache['probability_bytes'],))
    assert len(prior) == len(memories) == 1
    return entries, dict(
        trials=len(entries), hypotheses=next(iter(prior))[0], candidates=next(iter(prior))[1],
        graph_hypothesis_belief_cache_bytes=next(iter(memories)),
        decision_count=len(latencies), median_decision_ms=median(latencies),
        decision_ms_range=[min(latencies), max(latencies)], median_cache_ms=median(caches),
        cache_ms_range=[min(caches), max(caches)], observations=dict(observation_counts),
        graph_audit='One simulator clock, no simulator-pose subscriptions or velocity output',
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('suite', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    rows, report = evaluate(args.suite)
    args.output.mkdir(parents=True, exist_ok=True)
    with (args.output / 'verified-pilot.csv').open('x', newline='') as stream:
        fields = list(dict.fromkeys(key for row in rows for key in row))
        writer = csv.DictWriter(stream, fields)
        writer.writeheader()
        writer.writerows(rows)
    with (args.output / 'pilot-audit.json').open('x') as stream:
        json.dump(report, stream, indent=2)
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
