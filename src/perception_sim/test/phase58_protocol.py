"""Write an independent formal manifest without starting simulation."""
import argparse
import hashlib
import json
from pathlib import Path

from perception_sim.randomized_apartment import ROOMS, Scene, sample_clutter, sample_target, visibility_count


def protocol(seconds):
    package = Path(__file__).resolve().parents[1]
    world = package/'worlds/multiroom14_residential.sdf'
    collision_map = package/'maps/multiroom14_collision.yaml'
    scene = Scene.load(world)
    policies = ('fixed', 'nearest', 'nbv')
    rows = []
    for level, count in enumerate((0, 3, 7, 12)):
        for i in range(5):
            index = level * 5 + i
            clutter_seed, target_seed = 850100 + index, 860200 + index
            room = ROOMS[(i + level) % 4]
            region = ('surface' if room in ('living', 'dining') else 'adjacent') if i == 0 else 'any'
            if room == 'living' and level > 0:
                region = 'under'
            objects, lower, upper = sample_clutter(scene, clutter_seed, count)
            target = sample_target(scene, target_seed, lower, upper, room, region)
            rows.append(dict(id=f'l{level}-{i}', level=level, clutter_seed=clutter_seed,
                             target_seed=target_seed, gazebo_seed=870300 + index, target_room=room,
                             target_region=region, target=target, clutter=objects,
                             geometry_visibility=visibility_count(scene, collision_map, target, lower, upper),
                             policy_order=[policies[(index + j) % 3] for j in range(3)]))
    files = ('scripts/residential_active_search', 'scripts/residential_navigator', 'scripts/target_observer',
             'perception_sim/navigation.py', 'perception_sim/viewpoint_search.py',
             'perception_sim/search_geometry.py', 'perception_sim/randomized_apartment.py',
             'launch/residential_active_search.launch.py', 'launch/residential_navigation.launch.py',
             'worlds/multiroom14_residential.sdf', 'maps/multiroom14_collision.pgm',
             'maps/multiroom14_collision.yaml', 'maps/multiroom14_lidar_slice.pgm',
             'maps/multiroom14_lidar_slice.yaml')
    return dict(environment='b14', start='default', deadline_seconds=seconds, max_views=48,
                wall_guard_seconds=seconds + 110, goal_timeout=125., fixed_coverage=True, travel_weight=.0008,
                contact_audit=False, live_constraints=True, live_navigation=True, recover_live=True,
                controls=[dict(id='absent-low', level=1, clutter_seed=851001, gazebo_seed=871001,
                               target='none', policy_order=list(policies)),
                          dict(id='absent-high', level=3, clutter_seed=851002, gazebo_seed=871002,
                               target='none', policy_order=list(policies[1:]+policies[:1]))],
                source_sha256={file: hashlib.sha256((package/file).read_bytes()).hexdigest()
                               for file in files}, primary_runs=60, scenarios=rows)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--seconds', required=True, type=int, choices=(130, 240, 360))
    args = parser.parse_args()
    manifest = protocol(args.seconds)
    with args.output.open('x') as stream:
        json.dump(manifest, stream, indent=2)
        stream.write('\n')
