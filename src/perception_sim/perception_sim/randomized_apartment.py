"""Simulator/evaluator-only B14 scenario generation from independent RNG streams."""
import math
import xml.etree.ElementTree as ET

import numpy as np

from .search_geometry import Intrinsics, MARKER_HEIGHT, Scene, segment_blocked, within_xy
from .viewpoint_search import Candidates
from .navigation import Grid, Planner, PLAN_RADIUS


OBJECTS = (
    ('carton', (.43, .34, .36), '.59 .41 .24 1'),
    ('suitcase', (.60, .28, .49), '.19 .27 .33 1'),
    ('storage_bin', (.45, .34, .32), '.25 .39 .42 1'),
    ('laundry_basket', (.47, .39, .42), '.72 .72 .65 1'),
    ('stool', (.36, .36, .46), '.39 .28 .20 1'),
    ('moving_carton', (.50, .38, .55), '.57 .40 .25 1'),
)
ROOMS = ('living', 'bedroom', 'kitchen', 'dining')


def room(x, y):
    if abs(y) < 1.15:
        return 'hallway'
    return ('living' if y > 0 else 'bedroom') if x < 0 else ('kitchen' if y > 0 else 'dining')


def intersects(lo, hi, lower, upper):
    return np.any(np.all((lo < upper) & (hi > lower), axis=1))


def sample_clutter(scene, seed, count, blocked=False):
    rng = np.random.default_rng(seed)
    objects = []
    lower, upper = scene.lower.copy(), scene.upper.copy()
    if blocked:
        objects.append(('door_carton', (-3.5, .925), (1.05, .45, .62), '.59 .41 .24 1'))
        center = np.array((-3.5, .925, .31))
        half = np.array(objects[0][2]) / 2
        lower, upper = np.vstack((lower, center - half)), np.vstack((upper, center + half))
    for index in range(count):
        name, size, color = OBJECTS[index % len(OBJECTS)]
        half = np.array(size) / 2
        for _ in range(2000):
            x, y = rng.uniform((-6.45, -4.44), (6.45, 4.44))
            # Keep hall openings, cross-room openings and the initial corridor clear.
            if abs(y) < 2.15 or abs(x) < 1.25:
                continue
            center = np.array((x, y, half[2]))
            clearance = np.array((.34, .34, 0.))
            if intersects(center - half - clearance, center + half + clearance, lower, upper):
                continue
            objects.append((name, (float(x), float(y)), size, color))
            lower, upper = np.vstack((lower, center - half)), np.vstack((upper, center + half))
            break
        else:
            raise ValueError('Could not place the requested clutter with clearance')
    return objects, lower[len(scene.lower):], upper[len(scene.upper):]


def sample_target(scene, seed, clutter_lower, clutter_upper, requested_room='', region='any'):
    rng = np.random.default_rng(seed)
    labels = np.array(scene.layer)
    room_mask = np.array([room(x, y) in ROOMS and (not requested_room or room(x, y) == requested_room)
                          for x, y, _ in scene.hypotheses])
    if region == 'surface':
        room_mask &= labels != 'floor'
    elif region in ('floor', 'under', 'adjacent'):
        room_mask &= labels == 'floor'
    pool = np.flatnonzero(room_mask)
    if not len(pool):
        raise ValueError('No target support hypotheses in the requested region')
    lower = np.vstack((scene.lower, clutter_lower))
    upper = np.vstack((scene.upper, clutter_upper))
    for _ in range(4000):
        x, y, marker_z = scene.hypotheses[rng.choice(pool)]
        x, y = (x, y) + rng.uniform(-.065, .065, 2)
        if (abs(x) >= 6.86 or abs(y) >= 4.86 or room(x, y) not in ROOMS
                or (requested_room and room(x, y) != requested_room)):
            continue
        z = max(0., float(marker_z - MARKER_HEIGHT))
        yaw = float(rng.uniform(-math.pi, math.pi))
        c, s = math.cos(yaw), math.sin(yaw)
        corners = np.array([(.094*i, .026*j) for i in (-1, 1) for j in (-1, 1)])
        corners = corners @ np.array(((c, s), (-s, c))) + (x, y)
        supports = within_xy(corners, lower, upper) & np.isclose(upper[:, 2], z)
        if not np.any(supports.all(axis=0)):
            continue
        lo, hi = corners.min(axis=0), corners.max(axis=0)
        if intersects(np.r_[lo, z + .0001], np.r_[hi, z + .03], lower, upper):
            continue
        covered = intersects(np.r_[lo, z + .03], np.r_[hi, z + .50], lower, upper)
        adjacent = intersects(np.r_[lo - .16, z + .002], np.r_[hi + .16, z + .25], lower, upper)
        if (region == 'under' and not covered) or (region == 'adjacent' and not adjacent):
            continue
        return ','.join(map(str, (float(x), float(y), z, math.degrees(yaw))))
    raise ValueError('No physically supported, non-intersecting target found')


def append_clutter(world, objects):
    tree = ET.parse(world)
    scene = tree.getroot().find('world')
    for index, (name, (x, y), (dx, dy, dz), color) in enumerate(objects):
        model = ET.SubElement(scene, 'model', name=f'unknown_{name}_{index}')
        ET.SubElement(model, 'static').text = 'true'
        ET.SubElement(model, 'pose').text = f'{x} {y} {dz / 2} 0 0 0'
        link = ET.SubElement(model, 'link', name='body')
        for tag in ('collision', 'visual'):
            element = ET.SubElement(link, tag, name=tag)
            box = ET.SubElement(ET.SubElement(element, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = f'{dx} {dy} {dz}'
            if tag == 'visual':
                ET.SubElement(ET.SubElement(element, 'material'), 'ambient').text = color
                ET.SubElement(element.find('material'), 'diffuse').text = color
    tree.write(world, encoding='utf-8', xml_declaration=True)


def visibility_count(scene, collision_map, target, clutter_lower, clutter_upper):
    """Count static-map lattice headings clear of clutter locally with geometric sight of the marker center."""
    if target == 'none':
        return None
    x, y, z, yaw = map(float, target.split(','))
    yaw = math.radians(yaw)
    point = np.array([[x + .043 * math.cos(yaw), y + .043 * math.sin(yaw), z + MARKER_HEIGHT]])
    grid = Grid.load(collision_map)
    candidates = Candidates.sample(Planner(grid), .85)
    lower = np.vstack((scene.lower, clutter_lower))
    upper = np.vstack((scene.upper, clutter_upper))
    focal = 160. / math.tan(math.radians(35.))
    intrinsics = Intrinsics(focal, focal, 159.5, 119.5, 320, 240)
    count = 0
    for pose in candidates.poses:
        if intersects(np.r_[pose[:2] - PLAN_RADIUS, .01],
                      np.r_[pose[:2] + PLAN_RADIUS, .45], clutter_lower, clutter_upper):
            continue
        eye, axes = scene.camera_at(pose)
        if intrinsics.in_view((point - eye) @ axes)[0] and not segment_blocked(eye, point, lower, upper)[0]:
            count += 1
    return count
