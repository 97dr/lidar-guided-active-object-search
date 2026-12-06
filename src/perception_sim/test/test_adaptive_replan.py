import math

import numpy as np

from perception_sim.navigation import Follower, Plan, stopping_clear
from perception_sim.viewpoint_search import lidar_clears_hits


def fan(distance):
    angles = np.array([-.025, 0., .025])
    return distance * np.column_stack((np.cos(angles), np.sin(angles)))


def test_missing_or_occluded_scans_cannot_clear_a_remembered_return():
    hits = np.array([[1., 0.]])
    origin = np.zeros(2)
    clear = (origin, fan(1.4))
    blocked = (origin, fan(.94))
    assert not lidar_clears_hits(hits, [clear])[0]
    assert not lidar_clears_hits(hits, [clear, blocked])[0]
    assert not lidar_clears_hits(hits, [clear, (origin, np.empty((0, 2)))])[0]
    assert lidar_clears_hits(hits, [clear, clear])[0]


def test_reverse_egress_is_limited_to_first_connector_and_uses_signed_safety():
    plan = Plan(np.array([[0., 0.], [.25, 0.], [.8, 0.]]), .8)
    follower = Follower(plan, 0., 0., reverse_first=True)
    speed, turn, _ = follower.command(np.array([0., 0., math.pi]), 0.)
    assert -.12 <= speed < 0. and abs(turn) < 1e-8
    assert not stopping_clear(np.array([[-.34, 0.]]), speed, False)
    follower.command(np.array([.25, 0., math.pi]), 1.)
    speed, _, _ = follower.command(np.array([.25, 0., 0.]), 2.)
    assert speed > 0.


def test_lidar_occluded_hypothesis_is_not_penalized_by_negative_observation():
    from types import SimpleNamespace

    from perception_sim.viewpoint_search import TargetBelief, live_visibility

    hypotheses = np.array([[1., 0., .30], [1., 1., .30]])
    scene = SimpleNamespace(hypotheses=hypotheses, base_height=.14)
    probabilities = np.array([.6, .6, 0.])
    constrained = live_visibility(probabilities, scene, np.array([-1., 0., .30]), np.array([[0., 0.]]))
    assert np.allclose(constrained, [0., .6, 0.])
    belief = TargetBelief(hypotheses, .15)
    prior_odds = belief.mass[:-1] / belief.mass[-1]
    belief.update('negative', constrained)
    assert np.allclose(belief.mass[:-1] / belief.mass[-1], prior_odds * [1., .4])
