"""Audit frozen protocol, belief resets and evaluator/coordinator isolation from traces."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path


def jsonl(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def audit(root):
    freeze = json.loads((root / 'freeze.json').read_text())
    runs = jsonl(root / 'benchmark/summary.jsonl')
    frozen = freeze['cases']
    assert len(runs) == len(frozen)
    checks = Counter()
    initial_entropies = set()
    for run, case in zip(runs, frozen):
        assert [run[key] for key in ('scenario', 'target', 'start_pose', 'target_category', 'policy')] == case
        assert run['evaluator_exit'] == 0 and run['termination'] != 'incomplete'
        directory = Path(run['directory'])
        rows = jsonl(directory / 'decisions.jsonl')
        settings = next(row for row in rows if row['kind'] == 'run')
        assert settings['max_views'] == freeze['attempts'] and settings['sim_seconds'] == freeze['simulation_deadline_s']
        assert settings['travel_weight'] == freeze['travel_weight'] and settings['outside_prior'] == freeze['outside_prior']
        assert settings['live_constraints'] is True and settings['recover_live'] is False
        assert settings['detection_model'] == dict(peak=freeze['peak'],
                full_range=freeze['full_range_m'], max_range=freeze['cutoff_m'],
                min_pixels=freeze['min_pixels'], full_pixels=freeze['full_pixels'])
        initial_entropies.add(settings['prior_entropy'])
        terminal = rows[-1]
        assert terminal['kind'] == 'finished' and terminal['outcome'] == run['termination']
        decisions = [item for item in rows if item['kind'] == 'decision']
        results = [item for item in rows if item['kind'] == 'result']
        assert len(results) == len(decisions) == terminal['attempts'] <= freeze['attempts']
        if decisions:
            assert decisions[0]['decision'] == 1 and decisions[0]['selected_id'] is None
            assert decisions[0]['entropy_before'] == settings['prior_entropy']
        requested = [row['selected_id'] for row in decisions if row['selected_id'] is not None]
        assert len(set(requested)) == len(requested)
        for row in results:
            check = row['observation']
            checks[check] += 1
            if check == 'negative':
                assert row['outside_after'] >= row['outside_before'] and row['frames'] >= 3
            elif check in ('invalid', 'unavailable'):
                assert row['entropy_before'] == row['entropy_after']
                assert row['outside_before'] == row['outside_after']
            elif check == 'confirmed':
                assert all(map(math.isfinite, row['observed_position']))
        graph = json.loads((directory / 'graph.json').read_text())
        inputs = {item[0] for item in graph['inputs']}
        assert graph['clock_publishers'] == 1
        assert {'/scan', '/clock', '/navigation/localized_pose', '/target/position'} <= inputs
        assert not any(topic.startswith(('/world/', '/gazebo/', '/model/')) for topic in inputs)
        assert '/cmd_vel' not in {item[0] for item in graph['outputs']}
    assert len(initial_entropies) == 1
    return dict(evaluated_runs=len(runs), initial_entropy=initial_entropies.pop(),
                observation_windows=dict(checks), one_sim_clock_per_run=True,
                simulator_pose_input_in_search=False, coordinator_velocity_output=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    print(json.dumps(audit(args.root), indent=2))


if __name__ == '__main__':
    main()
