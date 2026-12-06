"""Evaluation-only exact-target geometry comparison against the planner's coarse grid."""
import argparse
from dataclasses import replace
import json
import math
from pathlib import Path

import numpy as np

from perception_sim.navigation import Grid, Planner
from perception_sim.residential_target import ENHANCED_PRESETS, pose
from perception_sim.search_geometry import (DetectionModel, Intrinsics, Scene, segment_blocked)
from perception_sim.viewpoint_search import Candidates, TravelField
from run_phase4c import PILOT


PACKAGE = Path(__file__).resolve().parents[1]


def target_points(target, *, bounds=(3.69, 3.09)):
    x, y, z, _, _, yaw = pose(target, '', ENHANCED_PRESETS, bounds=bounds)
    # Nine samples on each top color patch, plus each of the four side-patch centers.
    patch = []
    for color_y in (-.011, .011):
        patch.extend((u, v, .025) for u in np.linspace(.023, .063, 3)
                     for v in np.linspace(color_y - .01, color_y + .01, 3))
    patch.extend((u, side, .011) for side in (-.027, .027) for u in (.032, .054))
    c, s = math.cos(yaw), math.sin(yaw)
    return np.asarray(patch) @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + (x, y, z)


def audit(target, scene, candidates, reachable, intrinsics, *, bounds=(3.69, 3.09)):
    x, y, z, _, _, yaw = pose(target, '', ENHANCED_PRESETS, bounds=bounds)
    remote = np.array([x, y, z])
    head = remote + (.043 * math.cos(yaw), .043 * math.sin(yaw), .024)
    exact = replace(scene, hypotheses=head[None, :])
    nearest = int(np.argmin(np.linalg.norm(scene.hypotheses - head, axis=1)))
    model = DetectionModel()
    samples = target_points(target, bounds=bounds)
    observations = []
    for i, view in enumerate(np.vstack([np.zeros((1, 3)), candidates.poses])):
        eye, axes = scene.camera_at(view)
        in_frame = intrinsics.in_view((samples - eye) @ axes)
        visible = in_frame & ~segment_blocked(eye, samples, scene.lower, scene.upper)
        # Face normal gating avoids counting back-facing marker surfaces.
        visible[:18] &= eye[2] > z + .025
        lateral = (eye[:2] - remote[:2]) @ np.array([-math.sin(yaw), math.cos(yaw)])
        visible[18:20] &= lateral < -.027
        visible[20:22] &= lateral > .027
        q = float(model.likelihood(exact, intrinsics, (eye, axes))[0])
        grid_q = float(model.likelihood(replace(scene, hypotheses=scene.hypotheses[nearest:nearest+1]),
                                       intrinsics, (eye, axes))[0])
        observations.append(dict(candidate=i-1, reachable=bool(reachable[i-1]) if i else True,
                                 pose=view.tolist(), distance_m=float(np.linalg.norm(eye-head)),
                                 in_frame=int(in_frame.sum()), visible_samples=int(visible.sum()),
                                 q=q, nearest_grid_q=grid_q))
    # Validate placement with yaw-dependent remote extents against the conservative boxes.
    extent = np.abs(np.array([[math.cos(yaw), -math.sin(yaw)],
                              [math.sin(yaw), math.cos(yaw)]])) @ [.094, .026]
    lo, hi = remote + np.r_[-extent, .0002], remote + np.r_[extent, .0218]
    intersect = np.all((scene.upper > lo) & (scene.lower < hi), axis=1)
    ground = ((scene.upper[:, 2] <= .03)
              & np.all(scene.lower[:, :2] <= remote[:2], axis=1)
              & np.all(scene.upper[:, :2] >= remote[:2], axis=1))
    support = (np.all(scene.lower[:, :2] <= remote[:2] - extent, axis=1)
               & np.all(scene.upper[:, :2] >= remote[:2] + extent, axis=1)
               & (np.abs(scene.upper[:, 2] - z) < .003))
    eligible = [row for row in observations[1:] if row['reachable']]
    return dict(placement=target, ground_height_m=float(max(scene.upper[ground, 2], default=0.)),
                collision_box_overlaps=int(intersect.sum()),
                supporting_boxes=int(support.sum()), nearest_hypothesis=nearest,
                nearest_error_m=float(np.linalg.norm(scene.hypotheses[nearest] - head)),
                reachable_candidates=len(eligible),
                reachable_any_marker_sample=sum(row['visible_samples'] > 0 for row in eligible),
                reachable_positive_q=sum(row['q'] > 0 for row in eligible),
                max_q=max(row['q'] for row in eligible),
                max_grid_q=max(row['nearest_grid_q'] for row in eligible), views=observations)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--calibration', type=Path)
    args = parser.parse_args()
    calibration = Intrinsics(228.5037, 228.5037, 160., 120., 320, 240)
    if args.calibration:
        data = json.loads(args.calibration.read_text())
        k = data['k']
        calibration = Intrinsics(k[0], k[4], k[2], k[5], data['width'], data['height'])
    scene = Scene.load(PACKAGE / 'worlds/enhanced_residential.sdf')
    planner = Planner(Grid.load(PACKAGE / 'maps/enhanced_residential.yaml'))
    candidates = Candidates.sample(planner)
    reachable = np.isfinite(TravelField(planner).costs(np.zeros(2), candidates.cells, np.empty((0, 2))))
    results = {name: audit(target, scene, candidates, reachable, calibration)
               for name, target in {**{k: k for k in ENHANCED_PRESETS},
                                    **PILOT}.items()}
    with args.output.open('x') as stream:
        json.dump(results, stream, indent=2)


if __name__ == '__main__':
    main()
