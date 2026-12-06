import pytest

from phase4c_metrics import summarize
from run_phase4c import DEVELOPMENT, PILOT, POLICIES, matrix


def test_pilot_uses_same_target_and_budget_for_each_policy():
    cases = matrix('pilot')
    assert len(cases) == (len(PILOT) + 1) * len(POLICIES)
    for scene in (*PILOT, 'absent'):
        group = [row for row in cases if row[0] == scene]
        assert {row[2] for row in group} == set(POLICIES)
        assert len({(row[1], *row[3:]) for row in group}) == 1
    assert not set(PILOT).intersection(DEVELOPMENT)


def test_ablation_only_changes_decision_constraints():
    cases = matrix('ablation')
    for static, live in zip(cases[::2], cases[1::2]):
        assert static[:5] == live[:5] and static[6] == live[6]
        assert static[5] is False and live[5] is True


def test_metrics_distinguish_attempts_dispatches_and_observations():
    initial = dict(kind='decision', selected_id=None, sim_s=2.)
    dispatched = dict(kind='decision', selected_id=7, decision=2,
                      planning_ms=4., candidate_headings_excluded_by_live=2)
    failed = dict(kind='result', selected_id=7, navigation='failed', observation='unavailable')
    invalid = dict(kind='result', selected_id=None, navigation='initial_pose', observation='invalid')
    terminal = dict(kind='finished', outcome='viewpoint_budget', attempts=2, sim_s=4.,
                    elapsed_sim_s=2., entropy=5.2, unobserved_mass=.7)
    truth = [(1., (9., 9.)), (2., (0., 0.)), (3., (.3, .4)), (4., (.3, .5)),
             (5., (9., 9.))]
    rows = [initial, invalid, dispatched, dispatched, failed, terminal]
    metric = summarize(rows, truth, None)
    assert metric['actual_travel_m'] == pytest.approx(.6)
    assert metric['attempts'] == 2 and metric['successful_movements'] == 0
    assert metric['navigation_failures'] == 1 and metric['invalid_observations'] == 1
    assert metric['selected_ids'] == [7] and metric['median_decision_ms'] == 4.
    assert not metric['success'] and metric['localization_error_m'] is None
    assert summarize([], [], None)['termination'] == 'incomplete'


def test_confirmed_localization_metric_uses_evaluator_reference():
    rows = [dict(kind='result', selected_id=None, navigation='initial_pose', observation='confirmed',
                 observed_position=[1., 2., .1]),
            dict(kind='finished', outcome='target_confirmed', attempts=1, sim_s=4.,
                 elapsed_sim_s=1., entropy=1.2, unobserved_mass=.7)]
    report = summarize(rows, [], [1., 2., 0.])
    assert report['success'] and report['localization_error_m'] == pytest.approx(.1)
    assert report['actual_travel_m'] is None
