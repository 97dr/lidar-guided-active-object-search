"""Generate geometry evidence and exercise Environment B14 in isolated Gazebo trials."""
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

from audit_multiroom import CAMERA, PACKAGE
from diagnose_phase4c import audit, target_points
from perception_sim.multiroom_scenarios import STARTS, TARGETS_14
from perception_sim.navigation import Grid, Planner
from perception_sim.search_geometry import DetectionModel, Scene, segment_blocked
from perception_sim.viewpoint_search import Candidates, TravelField
from run_phase4c import launch_trial


WORLD = PACKAGE / 'worlds/multiroom14_residential.sdf'
MAP = PACKAGE / 'maps/multiroom14_collision.yaml'
BOUNDS = (6.86, 4.86)
SPACING = .85
DOORS = {
    'living hallway': (1, .925, -3.5), 'kitchen hallway': (1, .925, 3.5),
    'bedroom hallway': (1, -.925, -4.7), 'dining hallway': (1, -.925, 4.7),
    'north cross-room': (0, 0., 2.6), 'south cross-room': (0, 0., -2.6),
}
TOUR = (
    (-3.375, 2.875, 3*math.pi/4), (2.2, 2.6, 0.), (3.5, 0., -math.pi/2),
    (4.7, 0., -math.pi/2), (4.7, -1.6, math.pi), (2.2, -2.6, math.pi), (-2.2, -2.6, math.pi),
    (-4.7, -1.6, math.pi/2), (-4.7, 0., math.pi/2),
)


def geometry(output):
    output.mkdir(parents=True)
    scene, planner = Scene.load(WORLD), Planner(Grid.load(MAP))
    candidates = Candidates.sample(planner, SPACING)
    start = np.asarray(STARTS['default'])
    reachable = np.isfinite(TravelField(planner).costs(start[:2], candidates.cells, np.empty((0, 2))))
    model = DetectionModel()
    build_start = time.perf_counter()
    cache = np.stack([model.likelihood(scene, CAMERA, scene.camera_at(v)) for v in candidates.poses])
    timings = dict(reference_cache_ms=(time.perf_counter() - build_start) * 1000, cache_bytes=cache.nbytes)
    np.savez_compressed(output / 'reference-visibility.npz', candidate_poses=candidates.poses,
                        hypotheses=scene.hypotheses, likelihood=cache,
                        intrinsics=[CAMERA.fx, CAMERA.fy, CAMERA.cx, CAMERA.cy, CAMERA.width, CAMERA.height])
    records = {}
    for name, placement in TARGETS_14.items():
        value = ','.join(map(str, placement))
        record = audit(value, scene, candidates, reachable, CAMERA, bounds=BOUNDS)
        points = target_points(value, bounds=BOUNDS)
        record['clear_marker_rays_at_spawn'] = max(
            int(np.count_nonzero(~segment_blocked(scene.camera_at((*start[:2], yaw))[0],
                                                   points, scene.lower, scene.upper)))
            for yaw in np.linspace(-np.pi, np.pi, 72, endpoint=False))
        records[name] = {key: val for key, val in record.items() if key != 'views'}
    routes = []
    for begin, end in zip((STARTS['default'], *TOUR), TOUR):
        plan = planner.plan(begin[:2], end[:2])
        routes.append(dict(goal=end, length_m=plan.length, path=plan.points.tolist()))
    (output / 'geometry.json').write_text(json.dumps(dict(
        hypotheses=len(scene.hypotheses), candidates=len(candidates.poses), reachable=int(reachable.sum()),
        candidate_spacing_m=SPACING, openings=DOORS, targets=records, tour_routes=routes, **timings), indent=2))


def door_crossings(track):
    hits = set()
    for a, b in zip(track, track[1:]):
        for name, (axis, fixed, center) in DOORS.items():
            delta = b[axis] - a[axis]
            if abs(delta) > 1e-9 and 0 <= (t := (fixed - a[axis]) / delta) <= 1:
                lateral = a[1-axis] + t * (b[1-axis] - a[1-axis])
                if abs(lateral - center) < .6:
                    hits.add(name)
    return sorted(hits)


def runtime(output, target, tour):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Image
    from std_msgs.msg import String
    from check_navigation import Test
    from evaluate_navigation import at, seconds
    from probe_phase4c import images, inspect

    output.mkdir()
    rclpy.init()
    node = rclpy.create_node('multiroom14_verifier')
    nav = Test(node)
    frames, depths, statuses = (deque(maxlen=32) for _ in range(3))
    for topic, kind, buf in [('/rgbd/image', Image, frames), ('/rgbd/depth_image', Image, depths),
                             ('/target/status', String, statuses)]:
        node.create_subscription(kind, topic, lambda msg, queue=buf: queue.append(msg),
                                 qos_profile_sensor_data)
    scene = Scene.load(WORLD)
    points = target_points(','.join(map(str, TARGETS_14[target])), bounds=BOUNDS)
    start = STARTS['default']
    poses = [(None, 'spawn')]
    if tour:
        poses.extend((goal, 'tour') for goal in TOUR)
    else:
        poses.extend(((*start[:2], i*math.pi/4), 'spawn') for i in range(1, 8))
    rows, track = [], []
    try:
        nav.wait(lambda: nav.last().get('ready_to_observe') and frames and depths)
        start_sim, start_wall = nav.instrument.clock, time.monotonic()
        for pose, group in poses:
            state = 'initial'
            if pose is not None:
                state = nav.terminal(nav.start(pose))['state']
            settled = nav.instrument.clock
            nav.wait(lambda: nav.instrument.clock >= settled + 1.2)
            depth_by_stamp = {seconds(msg.header.stamp): msg for msg in depths}
            inspected = []
            for msg in frames:
                stamp = seconds(msg.header.stamp)
                if stamp <= settled + .2 or stamp not in depth_by_stamp:
                    continue
                try:
                    truth = at(nav.instrument.truth.copy(), stamp)
                    estimate = at(nav.instrument.estimate.copy(), stamp, tolerance=.25)
                except ValueError:
                    continue
                rgb, depth = images(msg, depth_by_stamp[stamp])
                row = inspect(scene, points, CAMERA, truth, rgb, depth)
                row['localization_error_m'] = float(np.linalg.norm(truth[:2] - estimate[:2]))
                inspected.append(row)
            # Drain the bounded truth queue after each leg to preserve long tours.
            track.extend((stamp, value[:2].tolist()) for stamp, value in nav.instrument.truth.copy()
                         if not track or stamp > track[-1][0])
            positives = []
            for message in statuses:
                data = json.loads(message.data)
                stamp = data.get('stamp')
                if stamp and stamp['sec'] + stamp['nanosec']/1e9 > settled + .2 and data['state'] == 'detected':
                    positives.append(data)
            rows.append(dict(group=group, goal=pose, state=state, frames=inspected,
                             online_detections=len(positives), actual_pose=nav.instrument.truth[-1][1].tolist()))
            (output / 'verification.json').write_text(json.dumps(dict(
                target=target, views=rows, doors_crossed=door_crossings([xy for _, xy in track]),
                real_time_factor=(nav.instrument.clock-start_sim)/(time.monotonic()-start_wall)), indent=2))
            print(target, group, state, len(inspected), len(positives), flush=True)
    finally:
        (output / 'truth-track.json').write_text(json.dumps(track))
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=('geometry', 'run', '_run'))
    parser.add_argument('output', type=Path)
    parser.add_argument('--target', choices=TARGETS_14, default='table')
    parser.add_argument('--tour', action='store_true')
    args = parser.parse_args()
    if args.mode == 'geometry':
        geometry(args.output)
    elif args.mode == '_run':
        runtime(args.output, args.target, args.tour)
    else:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        os.environ['GZ_PARTITION'] = f'b14_check_{os.getpid()}'
        command = ['ros2', 'launch', 'perception_sim', 'residential_navigation.launch.py',
                   'environment:=b14', f'target:={args.target}', 'gui:=false', 'rviz:=false']
        evaluator = [sys.executable, __file__, '_run', str(args.output), '--target', args.target]
        with args.output.with_suffix('.log').open('x') as file, launch_trial(command, file):
            subprocess.run(evaluator + (['--tour'] if args.tour else []), check=True)


if __name__ == '__main__':
    main()
