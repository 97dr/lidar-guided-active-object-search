"""Recompute Phase 4C CSV results from JSONL and evaluator samples."""
import argparse
import csv
import json
from pathlib import Path

from phase4c_metrics import summarize


def aggregate(directories):
    for suite in directories:
        for directory in sorted(suite.iterdir()):
            if not (directory / 'metrics.json').exists():
                continue
            recorded = json.loads((directory / 'metrics.json').read_text())
            metadata = json.loads((directory / 'metadata.json').read_text())
            trace = directory / 'decisions.jsonl'
            track = directory / 'truth-track.json'
            rows = [json.loads(line) for line in trace.read_text().splitlines()] if trace.exists() else []
            truth = json.loads(track.read_text()) if track.exists() else []
            run = next((row for row in rows if row['kind'] == 'run'), None)
            metric = summarize(rows, truth, metadata['reference_marker_m'], **metadata,
                               suite=suite.name, directory=str(directory),
                               wall_runtime_s=recorded['wall_runtime_s'],
                               evaluator_exit=recorded['evaluator_exit'])
            if run is not None and metric['termination'] != 'incomplete':
                results = [row for row in rows if row['kind'] == 'result']
                assert run['max_views'] == metadata['budget'] and len(results) == metric['attempts']
                assert metric['attempts'] <= metadata['budget']
                assert all(row['entropy_after'] == row['entropy_before'] for row in results
                           if row['observation'] in ('invalid', 'unavailable'))
                assert len(metric['selected_ids']) == len(set(metric['selected_ids']))
                graph = directory / 'graph.json'
                if graph.exists():
                    connections = json.loads(graph.read_text())
                    subscriptions = {topic for topic, _ in connections['inputs']}
                    publications = {topic for topic, _ in connections['outputs']}
                    assert connections['clock_publishers'] == 1, directory
                    assert subscriptions >= {'/scan', '/target/position', '/navigation/localized_pose'}
                    assert all(not name.startswith(('/world/', '/model/', '/gazebo/'))
                               for name in subscriptions)
                    assert '/cmd_vel' not in publications
                metric['initial_entropy'] = run['prior_entropy']
                cache = next((row['elapsed_ms'] for row in rows if row['kind'] == 'visibility_cache'), None)
                metric['visibility_cache_ms'] = cache
            yield metric


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('suites', type=Path, nargs='+')
    args = parser.parse_args()
    rows = list(aggregate(args.suites))
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with args.output.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
