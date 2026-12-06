"""Target-independent support geometry and pinhole camera visibility."""
from dataclasses import dataclass
import math
import xml.etree.ElementTree as ET

import numpy as np

from .navigation import rotation


MARKER_HEIGHT = .024
FLOOR_RESOLUTION = .25
SUPPORT_RESOLUTION = .17
SUPPORT_MODELS = ('coffee_table', 'dining_table', 'breakfast_bar', 'tv_stand')
BODY_TO_OPTICAL = np.array(((0., 0., 1.), (-1., 0., 0.), (0., -1., 0.)))


def planar_rotation(angle):
    matrix = np.eye(3)
    matrix[:2, :2] = rotation(angle)
    return matrix


def within_xy(points, lower, upper):
    return np.all((points[:, None, :] >= lower[None, :, :2])
                  & (points[:, None, :] <= upper[None, :, :2]), axis=2)


@dataclass(frozen=True)
class Scene:
    lower: np.ndarray
    upper: np.ndarray
    hypotheses: np.ndarray
    layer: tuple[str, ...]
    base_height: float
    camera_mount: np.ndarray
    camera_pitch: float

    @classmethod
    def load(cls, source):
        """Read only the canonical enhanced world, never a generated trial world."""
        world = ET.parse(source).getroot().find('world')
        if any(m.findtext('static') != 'true' and m.get('name') != 'rover'
               for m in world.findall('model')):
            raise ValueError('Expected canonical static world geometry and the rover')
        if any(model.get('name').startswith('unknown_') for model in world.findall('model')):
            raise ValueError('Trial clutter must not enter the search prior')
        if world.find("model[@name='television_remote']") is not None:
            raise ValueError('Trial target geometry must not enter the search prior')

        lowers, uppers, names = [], [], []
        rover = world.find("model[@name='rover']")
        base_height = float(rover.findtext('pose').split()[2])
        mount = np.fromstring(rover.findtext(".//sensor[@name='rgbd']/pose"), sep=' ')
        if mount[3] != 0 or mount[5] != 0:
            raise ValueError('Expected a camera mount with pitch only')
        for model in world.findall('model'):
            if model is rover:
                continue
            pose = np.fromstring(model.findtext('pose'), sep=' ')
            if np.any(pose[3:5]) or abs(math.sin(2 * pose[5])) > 1e-5:
                raise ValueError('Static prior requires cardinal box orientations')
            attitude = planar_rotation(pose[5])
            for item in model.findall('link/collision'):
                local = np.fromstring(item.findtext('pose'), sep=' ')
                if np.any(local[3:]):
                    raise ValueError('Static box pose has unsupported rotation')
                center = pose[:3] + attitude @ local[:3]
                half = abs(attitude) @ np.fromstring(item.findtext('geometry/box/size'), sep=' ') / 2
                lowers.append(center - half)
                uppers.append(center + half)
                names.append(model.get('name'))
        lower, upper, names = np.array(lowers), np.array(uppers), np.array(names)
        floor = (names == 'floor') & (upper[:, 2] <= .03)
        solid = names != 'floor'

        def unobstructed_support(xy, height):
            # A horizontal disk approximates the remote's clearance from supports/legs.
            touch = within_xy(xy, lower[solid] - .065, upper[solid] + .065)
            at_height = ((lower[solid, 2] < height[:, None] + .03)
                         & (upper[solid, 2] > height[:, None] + .004))
            keep = ~np.any(touch & at_height, axis=1)
            return np.column_stack((xy[keep], height[keep] + MARKER_HEIGHT))

        # The slab extends 12 cm past the interior envelope in both apartment worlds.
        slab = world.find("model[@name='floor']/link/collision[@name='slab']/geometry/box/size")
        half = (np.array([3.8, 3.2]) if slab is None else
                np.round(np.fromstring(slab.text, sep=' ')[:2] / 2 - .12, 6))
        xs, ys = (np.arange(round(-edge + .125, 6), round(edge - .10, 6), FLOOR_RESOLUTION)
                  for edge in half)
        xy = np.column_stack([array.ravel() for array in np.meshgrid(xs, ys)])
        floor_height = np.where(within_xy(xy, lower[floor], upper[floor]),
                                upper[floor, 2], 0.).max(axis=1)
        layers = [unobstructed_support(xy, floor_height)]
        labels = ['floor'] * len(layers[0])
        supports = SUPPORT_MODELS + ('bedside',) if 'bedside' in names else SUPPORT_MODELS
        for name in supports:
            options = np.flatnonzero(names == name)
            top = options[np.argmax(upper[options, 2])]
            axes = [np.arange(lo + .095, hi - .085, SUPPORT_RESOLUTION)
                    for lo, hi in zip(lower[top, :2], upper[top, :2])]
            points = np.column_stack([array.ravel() for array in np.meshgrid(*axes)])
            points = unobstructed_support(points, np.full(len(points), upper[top, 2]))
            layers.append(points)
            labels.extend([name] * len(points))
        return cls(lower, upper, np.vstack(layers), tuple(labels), base_height,
                   mount[:3], mount[4])

    def camera_at(self, pose):
        attitude = planar_rotation(pose[2])
        center = np.r_[pose[:2], self.base_height] + attitude @ self.camera_mount
        c, s = math.cos(self.camera_pitch), math.sin(self.camera_pitch)
        pitch = np.array(((c, 0., s), (0., 1., 0.), (-s, 0., c)))
        return center, attitude @ pitch @ BODY_TO_OPTICAL


def segment_blocked(origin, targets, lower, upper):
    """Batch segment/box slab tests, excluding the terminal 8 mm."""
    if not len(targets) or not len(lower):
        return np.zeros(len(targets), dtype=bool)
    rays = targets - origin
    parallel = np.abs(rays) < 1e-10
    denominator = np.where(parallel, 1., rays)[:, None, :]
    first = (lower[None, :, :] - origin) / denominator
    last = (upper[None, :, :] - origin) / denominator
    near = np.max(np.where(parallel[:, None, :], -np.inf, np.minimum(first, last)), axis=2)
    far = np.min(np.where(parallel[:, None, :], np.inf, np.maximum(first, last)), axis=2)
    outside = np.any(parallel[:, None, :] & ((origin < lower) | (origin > upper)), axis=2)
    end = 1. - .008 / np.maximum(np.linalg.norm(rays, axis=1), .008)
    return np.any(~outside & (np.maximum(near, 0.) <= np.minimum(far, end[:, None])), axis=1)


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    width: int
    height: int

    def in_view(self, optical):
        depth = optical[:, 2]
        safe = np.where(depth > 0., depth, 1.)
        u = self.fx * optical[:, 0] / safe + self.cx
        v = self.fy * optical[:, 1] / safe + self.cy
        return ((depth > .15) & (depth < 6.) & (u >= 3.) & (u < self.width - 3.)
                & (v >= 3.) & (v < self.height - 3.))


@dataclass(frozen=True)
class DetectionModel:
    peak: float = .82
    full_range: float = .85
    max_range: float = 2.40
    min_pixels: float = 2.
    full_pixels: float = 12.

    def validate(self):
        if not (0. < self.peak < 1. and 0.15 < self.full_range < self.max_range <= 6.
                and 0. < self.min_pixels < self.full_pixels):
            raise ValueError('Invalid assumed camera detection likelihood parameters')

    def likelihood(self, scene, calibration, camera):
        """Approximate per-hypothesis detection probability, with an absent bin."""
        eye, optical_to_world = camera
        rays = scene.hypotheses - eye
        optical = rays @ optical_to_world
        distance = np.linalg.norm(rays, axis=1)
        ids = np.flatnonzero(calibration.in_view(optical) & (distance < self.max_range))
        q = np.zeros(len(distance) + 1, dtype=np.float32)
        if not len(ids):
            return q

        blocked = segment_blocked(eye, scene.hypotheses[ids], scene.lower, scene.upper)
        ids = ids[~blocked]
        depth = optical[ids, 2]
        # Marker face area projected on the ray. The side factor averages unknown remote yaw.
        dz = -rays[ids, 2] / distance[ids]
        area = np.maximum(.041 * .042 * np.maximum(dz, 0.),
                          .55 * .042 * .019 * np.sqrt(np.maximum(1. - dz**2, 0.)))
        pixels = calibration.fx * calibration.fy * area / depth**2
        size = np.clip((pixels - self.min_pixels) / (self.full_pixels - self.min_pixels), 0., 1.)
        reliability = np.clip((self.max_range - distance[ids])
                              / (self.max_range - self.full_range), 0., 1.)
        q[ids] = self.peak * size * reliability
        return q
