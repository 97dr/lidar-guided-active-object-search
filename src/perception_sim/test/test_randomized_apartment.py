from pathlib import Path

import numpy as np
import pytest

from perception_sim.randomized_apartment import (
    Scene, append_clutter, room, sample_clutter, sample_target, visibility_count,
)
from perception_sim.residential_target import generate


PACKAGE = Path(__file__).resolve().parents[1]
WORLD = PACKAGE / 'worlds/multiroom14_residential.sdf'
MAP = PACKAGE / 'maps/multiroom14_collision.yaml'
MODEL = PACKAGE / 'models/television_remote/model.sdf'


def test_clutter_levels_are_reproducible_and_do_not_change_target_rng():
    scene = Scene.load(WORLD)
    for count in (0, 3, 7, 12):
        objects, lower, upper = sample_clutter(scene, 616, count)
        assert len(objects) == count
        assert objects == sample_clutter(scene, 616, count)[0]
        assert lower.shape == upper.shape == (count, 3)
        assert np.allclose(lower[:, 2], 0.)
    empty = np.empty((0, 3))
    first = sample_target(scene, 34, empty, empty, 'living', 'surface')
    assert first == sample_target(scene, 34, empty, empty, 'living', 'surface')
    assert first != sample_target(scene, 35, empty, empty, 'living', 'surface')
    x, y, z, _ = map(float, first.split(','))
    assert room(x, y) == 'living' and z > .1


def test_trials_never_become_static_priors(tmp_path):
    scene = Scene.load(WORLD)
    trial = tmp_path / 'trial.sdf'
    objects, lower, upper = sample_clutter(scene, 8, 7)
    target = sample_target(scene, 11, lower, upper, 'living', 'under')
    assert 0 <= visibility_count(scene, MAP, target, lower, upper) <= 552
    generate(WORLD, MODEL, trial, target, '', True, bounds=(6.86, 4.86))
    with pytest.raises(ValueError, match='target geometry'):
        Scene.load(trial)
    generate(WORLD, MODEL, trial, 'none', '', True, bounds=(6.86, 4.86))
    append_clutter(trial, objects)
    with pytest.raises(ValueError, match='Trial clutter'):
        Scene.load(trial)
    assert np.array_equal(scene.hypotheses, Scene.load(WORLD).hypotheses)


def test_observer_readiness_requires_fresh_usable_sensor_data():
    from perception_sim.viewpoint_search import observer_ready

    frames = [
        (0, 7., 'missing_data', 0.),
        (1_950_000_000, 7., 'invalid_data', 0.),
        (1_400_000_000, 7., 'negative', 0.),
        (1_950_000_000, 5., 'negative', 0.),
    ]
    assert not observer_ready(frames, 2_000_000_000, after=6.)
    frames.append((1_950_000_000, 8., 'negative', 0.))
    assert observer_ready(frames, 2_000_000_000, after=6.)


def test_fixed_coverage_scans_each_station_before_repeating():
    from perception_sim.navigation import Grid, Planner
    from perception_sim.viewpoint_search import Candidates

    candidates = Candidates.sample(Planner(Grid.load(MAP)), .85)
    scores = np.tile(np.arange(8), len(candidates.cells))[:, None]
    sweep = candidates.coverage_sweep(scores, np.array((-.1, 0.)))
    first_pass = sweep.fixed_order[:len(candidates.cells)]
    assert len(np.unique(first_pass // 8)) == len(candidates.cells)
    assert np.all(first_pass % 8 == 7)
    assert np.array_equal(np.sort(sweep.fixed_order), np.arange(len(candidates.poses)))
    assert np.array_equal(sweep.poses, candidates.poses)
