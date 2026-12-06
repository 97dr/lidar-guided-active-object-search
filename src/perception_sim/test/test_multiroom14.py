import numpy as np

from diagnose_phase4c import target_points
from perception_sim.multiroom_scenarios import STARTS, TARGETS_14
from perception_sim.navigation import Grid, Planner
from perception_sim.search_geometry import Scene, segment_blocked
from perception_sim.viewpoint_search import Candidates, TravelField
from verify_multiroom14 import BOUNDS, DOORS, MAP, SPACING, TOUR, WORLD, door_crossings


def test_expanded_geometry_candidates_and_tour():
    scene = Scene.load(WORLD)
    planner = Planner(Grid.load(MAP))
    candidates = Candidates.sample(planner, SPACING)
    costs = TravelField(planner).costs(np.asarray(STARTS['default'][:2]), candidates.cells, np.empty((0, 2)))
    assert len(scene.hypotheses) == 2014 and len(costs) == 552 and np.isfinite(costs).all()
    route = np.vstack([planner.plan(a[:2], b[:2]).points
                       for a, b in zip((STARTS['default'], *TOUR), TOUR)])
    assert set(door_crossings(route)) == set(DOORS)


def test_expanded_wall_occlusion_from_hallway():
    scene = Scene.load(WORLD)
    start = STARTS['default']
    for target in TARGETS_14.values():
        points = target_points(','.join(map(str, target)), bounds=BOUNDS)
        for angle in np.linspace(-np.pi, np.pi, 72, endpoint=False):
            eye, _ = scene.camera_at((*start[:2], angle))
            assert segment_blocked(eye, points, scene.lower, scene.upper).all()
