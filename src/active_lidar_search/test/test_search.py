from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from active_lidar_search.scenario import generate
from active_lidar_search.search import Belief, Scan, TARGET_RADIUS


ANGLES = np.linspace(-np.pi, np.pi, 360)


def simulated_circle(center):
    unit = np.column_stack((np.cos(ANGLES), np.sin(ANGLES)))
    projection = unit @ center
    discriminant = projection**2 - (center @ center - TARGET_RADIUS**2)
    return np.where((discriminant >= 0) & (projection > 0),
                    projection - np.sqrt(np.maximum(discriminant, 0)), np.inf)


def sensor(ranges):
    return Scan(ANGLES[0], ANGLES[1] - ANGLES[0], ranges, 0.08, 12.0)


def test_detects_circle_and_handles_scan_seam():
    for center in (np.array([1.7, 0.1]), np.array([-1.7, 0.0])):
        detections = sensor(simulated_circle(center)).target_candidates()
        assert len(detections) == 1
        assert np.linalg.norm(detections[0] - center) < 0.01


def test_rejects_straight_surface_and_blocked_motion():
    mask = np.abs(ANGLES) < 0.09
    scan = sensor(np.where(mask, 0.95 / np.maximum(np.cos(ANGLES), 1e-6), np.inf))
    assert scan.target_candidates() == []
    assert not scan.route_clear(np.array([1.2, 0.0]))
    assert scan.route_clear(np.array([0.0, 1.2]))


def test_miss_penalizes_visible_cells_and_preserves_hidden_mass_ratio():
    belief = Belief()
    scan = sensor(np.where(np.abs(ANGLES) < 0.2, 0.9, np.inf))
    hidden = belief.indices(np.array([1.7, 0.1]))
    visible = belief.indices(np.array([0.3, 1.1]))
    outside_range = belief.indices(np.array([-3.3, 0.1]))
    belief.update(np.zeros(2), 0.0, scan)
    assert np.isclose(belief.mass.sum(), 1)
    assert 0 < belief.mass[visible] < belief.mass[hidden]
    assert belief.mass[hidden] == belief.mass[outside_range]
    selected = belief.select(np.zeros(2), 0.0, scan, [np.zeros(2)])
    assert selected is not None and scan.route_clear(selected[2])


def test_detection_concentrates_belief_near_measured_center():
    center = np.array([1.7, 0.1])
    belief = Belief()
    scan = sensor(simulated_circle(center))
    belief.update(np.zeros(2), 0.0, scan, scan.target_candidates()[0])
    assert np.linalg.norm(belief.cells[np.argmax(belief.mass)] - center) < 0.21


def test_seeded_world_is_reproducible(tmp_path):
    world = Path(__file__).resolve().parents[2] / 'perception_sim/worlds/arena.sdf'
    destinations = [tmp_path / 'one.sdf', tmp_path / 'two.sdf']
    for destination in destinations:
        generate(world, destination, 'cluttered', 'random', 11, 0.003)
    assert destinations[0].read_bytes() == destinations[1].read_bytes()
    root = ET.parse(destinations[0])
    assert len(root.findall(".//model[@name='search_target']")) == 1
    assert root.findtext(".//lidar/noise/stddev") == '0.003'


def test_presentation_styling_preserves_collision_and_lidar(tmp_path):
    from active_lidar_search.presentation_scene import style_world

    baseline = Path(__file__).resolve().parents[2] / 'perception_sim/worlds/arena.sdf'
    scenario = tmp_path / 'presentation.sdf'
    generate(baseline, scenario, 'presentation', '3.2,0.35', 7, 0)
    before = ET.parse(scenario)
    style_world(scenario)
    after = ET.parse(scenario)
    for selector in ('.//collision', './/sensor', './/inertial', './/joint', './/physics'):
        assert [ET.tostring(element) for element in before.findall(selector)] == [
            ET.tostring(element) for element in after.findall(selector)]
    assert len(after.findall('.//visual')) > len(before.findall('.//visual'))
