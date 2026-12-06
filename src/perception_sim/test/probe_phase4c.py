"""Capture evaluator-selected physical views with autonomous search absent."""
import argparse
from collections import deque
import json
import os
import subprocess
import sys
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from check_navigation import Test
from diagnose_phase4c import PACKAGE, target_points
from evaluate_navigation import at, seconds
from run_phase4c import launch_trial
from perception_sim.search_geometry import Intrinsics, Scene, segment_blocked
from perception_sim.target_detection import ColorMarkerDetector, back_project


def images(rgb_msg, range_msg):
    rgb = np.ndarray((rgb_msg.height, rgb_msg.width, 3), dtype=np.uint8,
                     buffer=bytes(rgb_msg.data), strides=(rgb_msg.step, 3, 1))
    if rgb_msg.encoding == 'bgr8':
        rgb = rgb[..., ::-1]
    depth = np.ndarray((range_msg.height, range_msg.width), dtype=np.float32,
                       buffer=bytes(range_msg.data), strides=(range_msg.step, 4))
    return rgb, depth


def inspect(scene, geometry, camera, view, rgb, depth):
    eye, axes = scene.camera_at(view)
    local = (geometry - eye) @ axes
    in_view = camera.in_view(local)
    occluded = segment_blocked(eye, geometry, scene.lower, scene.upper)
    depth_residual = []
    for x, y, z in local[in_view]:
        u, v = int(camera.fx*x/z + camera.cx), int(camera.fy*y/z + camera.cy)
        value = depth[v, u]
        if np.isfinite(value):
            depth_residual.append(float(value - z))
    detected = ColorMarkerDetector().detect(rgb)
    point = back_project(detected, depth, (camera.fx, camera.fy, camera.cx, camera.cy)) if detected else None
    return dict(in_frame=int(in_view.sum()), clear_box_rays=int((in_view & ~occluded).sum()),
                depth_consistent_samples=sum(abs(delta) < .04 for delta in depth_residual),
                nearer_depth_samples=sum(delta < -.04 for delta in depth_residual),
                rgb_confidence=detected.confidence if detected else None,
                depth_localization_valid=point is not None)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('target')
    parser.add_argument('output', type=Path)
    parser.add_argument('poses', nargs='*', help='x,y,yaw_deg evaluation probes')
    parser.add_argument('--launch', action='store_true', help='Start a fresh isolated headless simulation')
    args = parser.parse_args()
    if args.launch:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        os.environ['GZ_PARTITION'] = f'phase4c_probe_{args.target}_{os.getpid()}'
        command = ['ros2', 'launch', 'perception_sim', 'residential_navigation.launch.py',
                   f'target:={args.target}', 'gui:=false', 'rviz:=false']
        with args.output.with_suffix('.log').open('x') as output, launch_trial(command, output):
            subprocess.run([sys.executable, __file__, args.target, str(args.output), '--', *args.poses],
                           check=True)
        return
    args.output.mkdir(parents=True)
    rclpy.init()
    node = rclpy.create_node('phase4c_probe')
    nav = Test(node)
    # The existing evaluation driver creates a velocity publisher but this probe never uses it.
    rgb, depth, status, info = deque(maxlen=40), deque(maxlen=40), deque(maxlen=50), []
    for topic, message, buffer in [
        ('/rgbd/image', Image, rgb), ('/rgbd/depth_image', Image, depth),
        ('/rgbd/camera_info', CameraInfo, info), ('/target/status', String, status),
    ]:
        node.create_subscription(message, topic, lambda msg, queue=buffer: queue.append(msg),
                                 qos_profile_sensor_data)
    scene = Scene.load(PACKAGE / 'worlds/enhanced_residential.sdf')
    geometry = target_points(args.target)
    results = []
    try:
        nav.wait(lambda: nav.last().get('ready_to_observe') and info and rgb and depth)
        if node.count_publishers('/clock') != 1 or node.count_publishers('/rgbd/image') != 1:
            raise RuntimeError('Probe requires a single clock and RGB camera publisher')
        k = info[-1].k
        camera = Intrinsics(k[0], k[4], k[2], k[5], info[-1].width, info[-1].height)
        for index, goal in enumerate([None, *args.poses]):
            terminal = 'initial'
            if goal is not None:
                x, y, yaw = map(float, goal.split(','))
                terminal = nav.terminal(nav.start((x, y, np.deg2rad(yaw))))['state']
                if terminal != 'succeeded':
                    results.append(dict(index=index, goal=goal, navigation=terminal))
                    continue
            now = nav.instrument.clock
            nav.wait(lambda: nav.instrument.clock >= now + 1.5)
            pairs, raw = [], None
            by_stamp = {seconds(message.header.stamp): message for message in depth}
            for message in rgb:
                stamp = seconds(message.header.stamp)
                if stamp < now + .35 or stamp not in by_stamp:
                    continue
                try:
                    view = at(list(nav.instrument.truth), stamp)
                except ValueError:
                    continue
                image, range_image = images(message, by_stamp[stamp])
                row = inspect(scene, geometry, camera, view, image, range_image)
                row.update(capture_s=stamp, pose=view.tolist())
                pairs.append(row)
                if raw is None or (row['depth_localization_valid'] and not raw[0]):
                    raw = row['depth_localization_valid'], image, range_image, stamp
            if raw is not None:
                _, image, range_image, stamp = raw
                cv2.imwrite(str(args.output / f'probe-{index}.png'), image[..., ::-1])
                np.save(args.output / f'probe-{index}-depth.npy', range_image)
                mm = np.where(np.isfinite(range_image), np.clip(range_image * 1000., 0., 65535.), 0.)
                cv2.imwrite(str(args.output / f'probe-{index}-depth-mm.png'), mm.astype(np.uint16))
            seen = [json.loads(msg.data) for msg in status]
            results.append(dict(index=index, goal=goal, navigation=terminal,
                                frames=pairs, image_stamp=None if raw is None else raw[-1],
                                observer=seen))
            (args.output / 'probes.json').write_text(json.dumps(results, indent=2))
            print(args.target, index, terminal, len(pairs), sum(row['depth_localization_valid']
                                                                 for row in pairs), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
