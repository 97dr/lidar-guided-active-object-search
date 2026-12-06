from pathlib import Path

import numpy as np
import pytest

from perception_sim.navigation import BODY_RADIUS, Grid, LiveRoutes, Planner
from perception_sim.viewpoint_search import Candidates, TravelField


def fixture():
    file = Path(__file__).resolve().parents[1] / 'maps/multiroom14_collision.yaml'
    planner = Planner(Grid.load(file))
    hits = np.c_[np.linspace(-4.02, -2.975, 8), np.full(8, .70)]
    return planner, hits


def test_safe_egress_from_planning_margin_keeps_other_rooms_reachable():
    planner, hits = fixture()
    start = np.array((-2.87, .35))
    routes = LiveRoutes(planner, hits)
    travel = TravelField(planner)
    candidates = Candidates.sample(planner, .85)
    assert not np.isfinite(travel.costs(start, candidates.cells, hits)).any()
    assert np.isfinite(travel.costs(start, candidates.cells, hits, routes)).sum() == 528
    plan = routes.plan(start, (3.425, 1.175))
    assert np.linalg.norm(plan.points[1] - start) <= .40
    samples = np.linspace(*plan.points[:2], 31)
    distances = np.linalg.norm(samples[:, None] - hits, axis=2)
    inside = distances[0] < planner.radius + .10
    assert np.all(np.diff(distances[:, inside], axis=0) >= -1e-10)
    assert distances.min() >= BODY_RADIUS + .055


def test_no_egress_below_safety_clearance_and_clearing_restores_route():
    planner, hits = fixture()
    start = np.array((-2.87, .48))
    goal = (3.425, 1.175)
    with pytest.raises(ValueError, match='No safe route'):
        LiveRoutes(planner, hits).plan(start, goal)
    clear_start = (-2.87, .35)
    assert LiveRoutes(planner, []).plan(clear_start, goal).length == planner.plan(clear_start, goal).length
