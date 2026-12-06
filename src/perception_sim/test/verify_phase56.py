"""Validate balanced B14 held-out results and observation invariants."""
import argparse
import json
from collections import Counter
from pathlib import Path
from statistics import median

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument('root', type=Path)
root = parser.parse_args().root
rows = [json.loads(line) for line in (root/'results.jsonl').read_text().splitlines()]
assert len(rows) == 12
manifest = json.loads((root/'manifest.json').read_text())
registered = {item['id']: item for item in manifest['scenarios'] if item['id'].endswith('-0')}
assert Counter(row['scenario'] for row in rows) == {case: 3 for case in registered}
starts = []
for case in registered:
    config = registered[case]
    cases = [row for row in rows if row['scenario'] == case]
    assert [row['policy'] for row in cases] == config['order']
    for row in cases:
        assert row['target'] == config['target'] and row['seed'] == config['gazebo_seed']
        assert row['budget'] == 16 and row['sim_seconds'] == 130 and row['travel_weight'] == .0008
        assert row['termination'] != 'incomplete' and row['evaluator_exit'] == 0
        trial = root / f"{case}-{row['policy']}"
        trace = [json.loads(line) for line in (trial/'decisions.jsonl').read_text().splitlines()]
        first = next(row for row in trace if row['kind'] == 'result')
        starts.append(first['observation'])
        assert first['selected_id'] is None
        assert not any(value['entropy_before'] != value['entropy_after']
                       for value in trace if value.get('observation') == 'invalid')
assert all(outcome == 'negative' for outcome in starts)
output = dict(balanced_cases=len(registered), completed_trials=len(rows),
              valid_initial_negatives=len(starts), total_wall_minutes=sum(row['wall_runtime_s'] for row in rows) / 60,
              wall_runtime_s=[min(row['wall_runtime_s'] for row in rows), max(row['wall_runtime_s'] for row in rows)],
              median_rtf=median(row['real_time_factor'] for row in rows),
              median_per_trial_latency_ms=median(row['median_decision_ms'] for row in rows),
              peak_rss_kib=max(row['peak_rss_kib'] for row in rows),
              invalid_observations=sum(row['invalid_observations'] for row in rows),
              invalid_window_retries=sum(row['invalid_retries'] for row in rows),
              median_of_run_median_localization_xy_m=median(row['median_localization_xy_m'] for row in rows),
              navigation_failures=sum(row['navigation_failures'] for row in rows))
(root/'protocol-verification.json').write_text(json.dumps(output, indent=2)+'\n')
print(json.dumps(output, indent=2))
