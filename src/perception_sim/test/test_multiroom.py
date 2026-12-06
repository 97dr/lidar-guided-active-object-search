import numpy as np

from audit_multiroom import WORLD, geometry
from perception_sim.navigation import Grid, Planner
from perception_sim.search_geometry import Scene
from run_multiroom import PILOT, room_at


def test_canonical_layout_connects_rooms_and_hides_representative_targets():
    data = geometry()
    assert data['hypotheses'] > 729 and data['candidates'] > 336
    assert sum(data['reachable_by_area'].values()) == data['candidates']
    assert set(data['reachable_by_area']) == {'hallway', 'living', 'bedroom', 'kitchen', 'dining'}
    for target in data['targets'].values():
        assert target['supporting_boxes'] and not target['collision_box_overlaps']
        assert target['reachable_positive_q'] > 0
    assert sum(row['start_headings_with_clear_marker_ray'] == 0
               for row in data['targets'].values()) > len(data['targets']) / 2
    assert all(route['min_sampled_grid_clearance_m'] >= .39 for route in data['routes'])
    for points in data['direct_cross_room_paths']:
        assert len({room_at(*point) for point in points}) == 2
    assert len(PILOT) == 5


def test_wall_and_door_both_exist_in_navigation_and_lidar_projection():
    directory = WORLD.parents[1] / 'maps'
    planner = Planner(Grid.load(directory / 'multiroom_collision.yaml'))
    lidar = Grid.load(directory / 'multiroom_lidar_slice.yaml')
    for grid in (planner.grid, lidar):
        x, y = grid.index(np.array([0.0, .95]))
        assert grid.occupied[y, x]
        x, y = grid.index(np.array([-2.4, .95]))
        assert not grid.occupied[y, x]
    assert planner.plan((-.1, 0.), (-1.2, 2.)).length > 3.
    assert len(Scene.load(WORLD.with_name('enhanced_residential.sdf')).hypotheses) == 729
