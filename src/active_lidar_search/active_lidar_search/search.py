"""LiDAR geometry, Bayesian target belief and local viewpoint selection."""
from dataclasses import dataclass
import math

import numpy as np


TARGET_RADIUS = 0.09
DETECTION_RANGE = 2.6
CLEARANCE = 0.38


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


@dataclass
class Scan:
    angle_min: float
    angle_step: float
    ranges: np.ndarray
    range_min: float
    range_max: float

    def __post_init__(self):
        self.angles = self.angle_min + self.angle_step * np.arange(len(self.ranges))
        self.hit = (np.isfinite(self.ranges) & (self.ranges >= self.range_min)
                    & (self.ranges < self.range_max))
        self.depth = np.where(self.hit, self.ranges,
                              np.where(np.isposinf(self.ranges) | (self.ranges >= self.range_max),
                                       self.range_max, 0.0))
        self.points = self.depth[:, None] * np.column_stack(
            (np.cos(self.angles), np.sin(self.angles)))

    def depth_at(self, bearings):
        indices = np.rint((wrap(bearings) - self.angle_min) / self.angle_step).astype(int)
        return self.depth[np.clip(indices, 0, len(self.depth) - 1)]

    def target_candidates(self):
        # Split at range discontinuities, including the seam of the 360-degree scan.
        gaps = np.linalg.norm(self.points - np.roll(self.points, -1, axis=0), axis=1)
        breaks = np.flatnonzero((gaps > 0.12) | ~self.hit | ~np.roll(self.hit, -1))
        if not len(breaks):
            return []
        order = (np.arange(len(self.depth)) + breaks[0] + 1) % len(self.depth)
        groups = np.split(order, np.flatnonzero(np.isin(order[:-1], breaks)) + 1)
        detections = []
        for group in groups:
            if len(group) < 4 or not np.all(self.hit[group]):
                continue
            points = self.points[group]
            if np.max(self.depth[group]) > DETECTION_RANGE:
                continue
            span = np.linalg.norm(points[-1] - points[0])
            if not 0.085 <= span <= 0.19 or np.max(np.ptp(points, axis=0)) > 0.20:
                continue
            chord = (points[-1] - points[0]) / span
            normal = np.array([-chord[1], chord[0]])
            if np.max(np.abs((points - points[0]) @ normal)) < 0.012:
                continue
            middle = points[len(points) // 2]
            center = middle * (1.0 + TARGET_RADIUS / np.linalg.norm(middle))
            for _ in range(5):
                delta = center - points
                distances = np.maximum(np.linalg.norm(delta, axis=1), 1e-6)
                jacobian = delta / distances[:, None]
                step, *_ = np.linalg.lstsq(jacobian, TARGET_RADIUS - distances, rcond=None)
                center += step
            residual = np.linalg.norm(center - points, axis=1) - TARGET_RADIUS
            if (np.sqrt(np.mean(residual**2)) < 0.014
                    and np.linalg.norm(center) > np.min(self.depth[group]) + 0.04
                    and np.linalg.norm(center - middle) < 0.13):
                detections.append(center)
        return detections

    def route_clear(self, goal_local, clearance=CLEARANCE):
        distance = np.linalg.norm(goal_local)
        if distance < 1e-6:
            return True
        # Check both line of sight and clearance of the entire swept footprint.
        bearing = math.atan2(goal_local[1], goal_local[0])
        if self.depth_at(bearing) < distance + clearance:
            return False
        points = self.points[self.hit]
        along = np.clip(points @ goal_local / distance**2, 0.0, 1.0)
        offsets = points - along[:, None] * goal_local
        return bool(np.all(np.sum(offsets**2, axis=1) >= clearance**2))


def rotate(points, heading):
    c, s = math.cos(heading), math.sin(heading)
    return points @ np.array([[c, s], [-s, c]])


class Belief:
    resolution = 0.20
    origin = np.array([-3.8, -3.2])
    width, height = 38, 32

    def __init__(self):
        xs, ys = np.meshgrid(np.arange(self.width), np.arange(self.height))
        self.cells = self.origin + self.resolution * (np.column_stack(
            (xs.ravel(), ys.ravel())) + 0.5)
        self.mass = np.full(len(self.cells), 1.0 / len(self.cells))
        # Positive means occupied, negative means observed free, zero means unknown.
        self.geometry = np.zeros(len(self.cells), dtype=np.int8)

    def visibility(self, position, heading, scan):
        relative = self.cells - position
        distance = np.linalg.norm(relative, axis=1)
        angle = np.arctan2(relative[:, 1], relative[:, 0]) - heading
        depth = scan.depth_at(angle)
        margin = self.resolution * 0.71 + TARGET_RADIUS
        visible = (depth >= distance - margin) & (depth > 0) & (distance > 0.28)
        return visible, distance, depth

    @staticmethod
    def detection_probability(distance):
        # A close observable target is still not guaranteed to produce a usable arc.
        return np.where((distance >= 0.28) & (distance <= DETECTION_RANGE),
                        np.clip(0.94 - 0.19 * distance, 0.45, 0.9), 0.0)

    def update(self, position, heading, scan, detection=None):
        visible, distance, depth = self.visibility(position, heading, scan)
        free = depth > distance + self.resolution
        hit_points = position + rotate(scan.points[scan.hit], heading)
        index = self.indices(hit_points)
        self.geometry[free] = -1
        self.geometry[index[index >= 0]] = 1
        p_detect = np.where(visible, self.detection_probability(distance), 0.0)
        if detection is None:
            likelihood = 1.0 - p_detect
        else:
            error = np.linalg.norm(self.cells - detection, axis=1)
            likelihood = 0.005 + p_detect * np.exp(-0.5 * (error / 0.16)**2)
        self.mass *= likelihood
        self.mass /= self.mass.sum()

    def indices(self, points):
        bins = np.floor((points - self.origin) / self.resolution).astype(int)
        x, y = bins[..., 0], bins[..., 1]
        valid = (x >= 0) & (x < self.width) & (y >= 0) & (y < self.height)
        return np.where(valid, y * self.width + x, -1)

    def expected_detection(self, viewpoint):
        relative = self.cells - viewpoint
        distance = np.linalg.norm(relative, axis=1)
        fractions = np.linspace(0.12, 0.88, 16)
        samples = viewpoint + relative[:, None, :] * fractions[None, :, None]
        index = self.indices(samples)
        # Ignore endpoint cells so a hypothesis on the observed target surface stays visible.
        before_target = (1.0 - fractions)[None, :] * distance[:, None] > 0.25
        blocked = np.any((index >= 0) & (self.geometry[index] > 0) & before_target, axis=1)
        return float(self.mass @ (self.detection_probability(distance) * ~blocked))

    def select(self, position, heading, scan, visited):
        candidates = []
        for radius in (0.85, 1.40):
            for angle in np.arange(16) * (2 * np.pi / 16):
                offset = radius * np.array([math.cos(angle), math.sin(angle)])
                viewpoint = position + offset
                if (self.indices(viewpoint) < 0
                        or any(np.linalg.norm(viewpoint - past) < 0.55 for past in visited)
                        or not scan.route_clear(rotate(offset, -heading))):
                    continue
                probability = self.expected_detection(viewpoint)
                cost = 0.045 * radius + 0.009 * abs(wrap(angle - heading))
                candidates.append((probability - cost, probability, viewpoint))
        return max(candidates, key=lambda item: item[0], default=None)
