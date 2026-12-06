"""Phase 4B probability, camera geometry, routing, and policy checks."""
from pathlib import Path

import numpy as np
import pytest

from perception_sim.navigation import Grid, Planner
from perception_sim.search_geometry import DetectionModel, Intrinsics, Scene, segment_blocked
from perception_sim.viewpoint_search import (
    HEADING_COUNT, Candidates, Frame, ScanEvidence, TargetBelief, TravelField, limit_reason,
    live_visibility, observation_event, rank_choices,
)


def test_negative_preserves_occluded_and_outside_odds_and_normalizes():
    belief = TargetBelief(np.zeros((3, 3)), outside_prior=.25)
    assert belief.update('negative', np.array([.8, 0., .2, 0.]))
    assert np.allclose(belief.mass, np.array([.2, 1., .8, 1.]) / 3)
    assert np.isclose(belief.mass.sum(), 1.)
    for _ in range(300):
        belief.update('negative', np.array([.8, 0., .2, 0.]))
    assert np.isclose(belief.mass.sum(), 1.)
    assert belief.mass[-1] > .49


def test_invalid_observation_does_not_update():
    belief = TargetBelief(np.zeros((2, 3)))
    prior = belief.mass.copy()
    assert not belief.update('invalid')
    assert np.array_equal(prior, belief.mass)
    with pytest.raises(ValueError):
        belief.update('negative', np.array([np.nan, 0., 0.]))


def test_observation_aggregation_requires_fresh_distinct_frames():
    negative = Frame(1., 'negative', 0.)
    assert observation_event([negative] * 3)[0] == 'invalid'
    frames = [negative, Frame(1.15, 'negative', 0.), Frame(1.3, 'negative', 0.)]
    assert observation_event(frames) == ('negative', None, 1.15)
    assert observation_event(frames + [Frame(1.29, 'invalid_data', 0.)])[0] == 'invalid'
    p = np.array([1., -.1, .026])
    first = Frame(1., 'detected', .9, p)
    assert observation_event([first, Frame(1.3, 'detected', .8, p + .25)])[0] == 'invalid'
    result, point, _ = observation_event([first, Frame(1.3, 'detected', .8, p + .02)])
    assert result == 'confirmed'
    assert np.allclose(point, p + .01)
    belief = TargetBelief(np.array([p, p + .75]))
    belief.update(result, np.zeros(3), point)
    assert belief.mass[0] > .95


def test_pinhole_horizontal_vertical_checks():
    camera = Intrinsics(225., 225., 160., 120., 320, 240)
    rays = np.array([[0., 0., 1.], [.8, 0., 1.], [0., .6, 1.], [0., 0., -1.]])
    assert camera.in_view(rays).tolist() == [True, False, False, False]


def test_occlusion_preserves_under_furniture_sightline_and_live_height():
    lower = np.array([[.55, -.25, .24]])
    upper = np.array([[.98, .25, .48]])
    eye = np.array([0., 0., .20])
    points = np.array([[1.2, 0., .34], [1.2, 0., .024]])
    assert segment_blocked(eye, points, lower, upper).tolist() == [True, False]
    scene = Scene(lower, upper, points, ('floor', 'floor'), .14, np.zeros(3), 0.)
    q = live_visibility(np.array([.8, .8, 0.]), scene, eye, np.array([[.75, 0.]]))
    assert q.tolist() == [0., .8, 0.]


def test_camera_apparent_size_and_visibility_use_physical_height():
    eye = np.array([0., 0., .4])
    center = np.array([0., 0., .26])
    points = np.array([[.70, 0., .024], [1.8, 0., .024], [1.9, 0., 1.12]])
    lo, hi = np.empty((0, 3)), np.empty((0, 3))
    scene = Scene(lo, hi, points, ('floor',) * 3, .14, center, .17453)
    assert np.allclose(scene.camera_at(np.zeros(3))[0], eye)
    q = DetectionModel().likelihood(scene, Intrinsics(228.5, 228.5, 160, 120, 320, 240),
                                    scene.camera_at(np.zeros(3)))
    assert q[0] > q[1] > 0.
    assert q[2] == q[3] == 0.


def test_travel_cost_uses_detours_and_rejects_live_blocked_corridor():
    grid = np.zeros((40, 52), dtype=bool)
    grid[:, 24:26] = True
    grid[21:34, 24:26] = False
    planner = Planner(Grid(grid, .10, np.zeros(2)), radius=.29)
    field = TravelField(planner)
    start, goal = np.array([1.05, 1.05]), np.array([[38, 10]])
    costs = field.costs(start, goal, np.empty((0, 2)))
    assert len(costs) == HEADING_COUNT and (costs > 3.7).all()
    hits = np.array([[2.5, 2.6], [2.5, 2.9]])
    assert np.isinf(field.costs(start, goal, hits)).all()
    assert not field.path_clear(np.array([[1.5, 2.75], [3.5, 2.75]]), hits)



def test_route_cost_is_stable_across_a_start_grid_boundary():
    grid = Grid(np.zeros((50, 50), dtype=bool), .05, np.zeros(2))
    field = TravelField(Planner(grid))
    goals = np.array([[40, 31], [20, 11]])
    clear = np.empty((0, 2))
    a = field.costs(np.array([1.4999, 1.525]), goals, clear)
    b = field.costs(np.array([1.5001, 1.525]), goals, clear)
    assert np.max(np.abs(a - b)) < .001


def test_scan_evidence_requires_spatial_and_two_capture_support():
    occupied = np.zeros((40, 40), dtype=bool)
    occupied[:, 20] = True
    evidence = ScanEvidence(Grid(occupied, .1, np.zeros(2)))
    points = np.array([[2.01, .5], [2.04, .54], [1., .5], [1.06, .55], [.45, 1.5]])
    assert evidence.extra_returns(points).shape == (2, 2)
    assert len(evidence.confirmed([points])) == 0
    consistent = evidence.confirmed([evidence.extra_returns(points), np.array([[1.04, .55]])])
    assert len(consistent) == 1


def test_policy_utility_cost_and_deterministic_ties():
    candidates = Candidates(np.zeros((4, 3)), np.zeros((1, 2)), np.array([2, 1, 0, 3]))
    costs = np.array([1., 2., 1., np.inf])
    probabilities = np.array([.20, .30, .20, .90])
    assert rank_choices('fixed', candidates, costs, probabilities, .20, 0.)[0].tolist() == [2, 1, 0]
    assert rank_choices('nearest', candidates, costs, probabilities, .20, 0.)[0].tolist() == [0, 2, 1]
    ranked, score = rank_choices('nbv', candidates, costs, probabilities, .05, 0.)
    assert ranked.tolist() == [1, 0, 2]
    assert np.isclose(score[1], .20)
    assert rank_choices('nbv', candidates, costs, probabilities, .20, 0.)[0][0] == 0


def test_phase_budget_and_static_target_isolation(tmp_path):
    assert limit_reason(1, 2, 1., 5.) is None
    assert limit_reason(2, 2, 1., 5.) == 'viewpoint_budget'
    assert limit_reason(1, 2, 5., 5.) == 'time_budget'
    world = Path(__file__).resolve().parents[1] / 'worlds' / 'enhanced_residential.sdf'
    scene = Scene.load(world)
    assert len(scene.hypotheses) > 600 and 'coffee_table' in scene.layer
    trial = tmp_path / 'trial.sdf'
    trial.write_text(world.read_text().replace('</world>',
        '<model name="television_remote"><static>true</static></model></world>'))
    with pytest.raises(ValueError, match='must not enter'):
        Scene.load(trial)
