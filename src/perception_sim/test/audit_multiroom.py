"""Check the canonical map/target geometry, plus optional isolated Gazebo observations."""
import argparse
from collections import deque
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time

import numpy as np

from audit_enhanced_layout import PACKAGE
from diagnose_phase4c import audit, target_points
from perception_sim.multiroom_scenarios import STARTS, TARGETS
from perception_sim.navigation import Grid, Planner, wrap
from perception_sim.search_geometry import DetectionModel, Intrinsics, Scene, segment_blocked
from perception_sim.viewpoint_search import Candidates, TravelField
from run_multiroom import room_at


CAMERA = Intrinsics(228.503681, 228.503681, 160, 120, 320, 240)
BOUNDS = (4.86, 3.86)
GOALS = ((-1.2, 2., 0.), (1.15, 2.45, 0.), (1.25, -2.65, 0.), (-1.55, -2.5, 0.))
WORLD = PACKAGE / 'worlds/multiroom_residential.sdf'


def packed(target):
    return ','.join(map(str, TARGETS[target]))


def geometry():
    scene = Scene.load(WORLD)
    planner = Planner(Grid.load(PACKAGE / 'maps/multiroom_collision.yaml'))
    candidates = Candidates.sample(planner)
    start = np.asarray(STARTS['default'])
    reachable = np.isfinite(TravelField(planner).costs(start[:2], candidates.cells, np.empty((0, 2))))
    routes = []
    for target in GOALS:
        route = planner.plan(start[:2], target[:2])
        samples = np.concatenate([np.linspace(a, b, 100) for a, b in zip(route.points, route.points[1:])])
        clearance = min(float(planner.clearance[y, x]) for x, y in map(planner.grid.index, samples))
        routes.append(dict(room=room_at(*target[:2]), meters=route.length,
                           min_sampled_grid_clearance_m=clearance, path=route.points.tolist()))
    # These two paths require direct observation of the cross-room openings,
    # while the corridor-to-room paths use a different entrance.
    cross = [planner.plan(a[:2], b[:2]).points.tolist()
             for a, b in [(GOALS[0], GOALS[1]), (GOALS[2], GOALS[3])]]
    targets = {}
    for name in TARGETS:
        placement = packed(name)
        record = audit(placement, scene, candidates, reachable, CAMERA, bounds=BOUNDS)
        marker = target_points(placement, bounds=BOUNDS)
        initial = []
        for yaw in np.linspace(-np.pi, np.pi, 72, endpoint=False):
            eye, axes = scene.camera_at((*start[:2], yaw))
            in_fov = CAMERA.in_view((marker - eye) @ axes)
            blocked = segment_blocked(eye, marker, scene.lower, scene.upper)
            initial.append(int(np.count_nonzero(in_fov & ~blocked)))
        record['start_headings_with_clear_marker_ray'] = sum(count > 0 for count in initial)
        targets[name] = record
    counts = {}
    for x, y, _ in candidates.poses[reachable]:
        name = room_at(x, y)
        counts[name] = counts.get(name, 0) + 1
    return dict(hypotheses=len(scene.hypotheses), candidates=len(candidates.poses),
                reachable_by_area=counts, routes=routes, direct_cross_room_paths=cross,
                targets=targets)


def save_cache(output):
    scene = Scene.load(WORLD)
    planner = Planner(Grid.load(PACKAGE / 'maps/multiroom_collision.yaml'))
    poses = Candidates.sample(planner).poses
    model = DetectionModel()
    likelihood = np.stack([model.likelihood(scene, CAMERA, scene.camera_at(pose)) for pose in poses])
    with output.open('xb') as file:
        np.savez_compressed(file, candidate_poses=poses, hypotheses=scene.hypotheses,
                            likelihood=likelihood,
                            intrinsics=[CAMERA.fx, CAMERA.fy, CAMERA.cx, CAMERA.cy,
                                        CAMERA.width, CAMERA.height],
                            detection_parameters=[model.peak, model.full_range, model.max_range,
                                                  model.min_pixels, model.full_pixels])


def runtime(output, target, probe_only=False):
    import cv2
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image, LaserScan
    from std_msgs.msg import String

    from check_navigation import Test
    from evaluate_navigation import at, seconds
    from probe_phase4c import images, inspect

    output.mkdir()
    rclpy.init()
    node = rclpy.create_node('multiroom_evaluator')
    nav = Test(node)
    rgb, depth, scans, observer = (deque(maxlen=32) for _ in range(4))
    for topic, kind, buffer in [('/rgbd/image', Image, rgb), ('/rgbd/depth_image', Image, depth),
                                ('/scan', LaserScan, scans), ('/target/status', String, observer)]:
        node.create_subscription(kind, topic, lambda msg, queue=buffer: queue.append(msg),
                                 qos_profile_sensor_data)
    scene = Scene.load(WORLD)
    marker = target_points(packed(target), bounds=BOUNDS)
    start = STARTS['default']
    rows = []
    try:
        nav.wait(lambda: nav.last().get('ready_to_observe') and rgb and depth and scans)
        if node.count_publishers('/clock') != 1:
            raise RuntimeError('Audit requires exactly one simulator clock')
        started_sim, started_wall = nav.instrument.clock, time.monotonic()
        north_south = {}
        scan = scans[-1]
        for name, yaw in (('north', np.pi/2), ('south', -np.pi/2)):
            index = round((yaw - scan.angle_min) / scan.angle_increment)
            north_south[name] = scan.ranges[index]
        goals = [(None, 'spawn')]
        if probe_only:
            probes = {
                'table': (((-.975, 1.975, 2.35619449), 'living-oblique'),
                          ((-.675, 2.25, 2.55), 'living-target-view')),
                'kitchen_floor': (((.975, 1.975, 0.), 'kitchen-target-view'),),
            }
            goals.extend(probes[target])
        else:
            goals.extend(((*start[:2], i * np.pi / 4), 'spawn-sweep') for i in range(1, 8))
        if target == 'table' and not probe_only:
            goals.extend((goal, room_at(*goal[:2])) for goal in (GOALS[0], GOALS[1], GOALS[2], GOALS[3]))
            goals.append(((-1.625, 1.975, 1.5707963268), 'living-target-view'))
        for index, (goal, region) in enumerate(goals):
            state = 'initial' if goal is None else nav.terminal(nav.start(goal))['state']
            epoch = nav.instrument.clock
            nav.wait(lambda: nav.instrument.clock >= epoch + 1.35)
            captures = []
            by_stamp = {seconds(item.header.stamp): item for item in depth}
            for image in rgb:
                stamp = seconds(image.header.stamp)
                if stamp <= epoch + .25 or stamp not in by_stamp:
                    continue
                try:
                    truth = at(list(nav.instrument.truth), stamp)
                    estimate = at(list(nav.instrument.estimate), stamp, tolerance=.25)
                except ValueError:
                    continue
                color, meters = images(image, by_stamp[stamp])
                measured = inspect(scene, marker, CAMERA, truth, color, meters)
                measured.update(position_error_m=float(np.linalg.norm(truth[:2]-estimate[:2])),
                                heading_error_deg=float(abs(math.degrees(wrap(truth[2]-estimate[2])))))
                if not captures:
                    cv2.imwrite(str(output / f'frame-{index:02d}.png'), color[..., ::-1])
                    np.save(output / f'depth-{index:02d}.npy', meters)
                captures.append(measured)
            statuses = [data for msg in observer if (data := json.loads(msg.data)).get('stamp')
                        and data['stamp']['sec'] + data['stamp']['nanosec']/1e9 > epoch + .25]
            truth = nav.instrument.truth[-1][1]
            rows.append(dict(goal=goal, actual_pose=truth.tolist(), state=state, region=region,
                             capture_count=len(captures), frames=captures, observer_events=statuses))
            (output / 'runtime.json').write_text(json.dumps(dict(
                target=target, initial_side_ranges_m=north_south, views=rows,
                real_time_factor=(nav.instrument.clock-started_sim)/(time.monotonic()-started_wall)),
                indent=2))
            print(target, region, state, len(captures),
                  sum(frame['depth_localization_valid'] for frame in captures), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('geometry', 'verify', '_verify'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--target', default='table')
    parser.add_argument('--cache-output', type=Path, help='Save a target-independent reference cache')
    parser.add_argument('--probe-only', action='store_true')
    args = parser.parse_args()
    if args.mode == 'geometry':
        with args.output.open('x') as file:
            json.dump(geometry(), file, indent=2)
        if args.cache_output:
            save_cache(args.cache_output)
    elif args.mode == '_verify':
        runtime(args.output, args.target, args.probe_only)
    else:
        from run_phase4c import launch_trial
        args.output.parent.mkdir(parents=True, exist_ok=True)
        os.environ['GZ_PARTITION'] = f'multiroom_verify_{os.getpid()}'
        command = ['ros2', 'launch', 'perception_sim', 'residential_navigation.launch.py',
                   'environment:=b', f'target:={args.target}', 'gui:=false', 'rviz:=false']
        with args.output.with_suffix('.log').open('x') as file, launch_trial(command, file):
            command = [sys.executable, __file__, '_verify', str(args.output), '--target', args.target]
            if args.probe_only:
                command.append('--probe-only')
            subprocess.run(command, check=True)


if __name__ == '__main__':
    main()
