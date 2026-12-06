from collections import Counter

from perception_sim.viewpoint_search import fresh_recovery_scan
from run_phase5 import ABSENT, HOLDOUT, POLICIES, benchmark_cases


def test_balanced_policy_order_and_conditions():
    cases = list(benchmark_cases(HOLDOUT + ABSENT))
    assert len(cases) == 42
    first_policy = Counter()
    for index in range(0, len(HOLDOUT) * 3, 3):
        pair = cases[index:index+3]
        assert len({item[:4] for item in pair}) == 1
        assert {item[-1] for item in pair} == set(POLICIES)
        first_policy[pair[0][-1]] += 1
    assert first_policy == dict.fromkeys(POLICIES, 4)
    assert len({item[2] for item in HOLDOUT}) == 3


def test_block_recovery_requires_new_distinct_transformed_scans():
    blocked, now = 1_000_000_000, 2_000_000_000
    fresh = [(1_650_000_000, []), (1_870_000_000, [])]
    assert fresh_recovery_scan(now, blocked, fresh)
    assert not fresh_recovery_scan(now, blocked, [fresh[0], fresh[0]])
    assert not fresh_recovery_scan(now, blocked, [(blocked, []), fresh[0]])
    assert not fresh_recovery_scan(now, blocked, [(1_250_000_000, []), fresh[0]])
    assert not fresh_recovery_scan(now, blocked, [(2_010_000_000, []), fresh[0]])
    assert not fresh_recovery_scan(now - 150_000_000, blocked, fresh)
