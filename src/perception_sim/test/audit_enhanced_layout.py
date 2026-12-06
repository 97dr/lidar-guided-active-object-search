"""Verify the Phase 3.5 asset set and regenerate its optional collision map."""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from perception_sim.residential_target import ENHANCED_PRESETS


PACKAGE = Path(__file__).resolve().parents[1]
RESOLUTION = 0.05
ORIGIN = (-4.0, -3.4)
WIDTH, HEIGHT = 160, 136


def box_bounds(model):
    x, y, z, _, _, yaw = map(float, model.findtext('pose').split())
    cosine, sine = math.cos(yaw), math.sin(yaw)
    # All room and furnishing boxes are aligned to cardinal axes.
    assert min(abs(sine), abs(cosine)) < 1e-5
    for item in model.findall('link/collision'):
        a, b, c, roll, pitch, rotation = map(float, item.findtext('pose').split())
        assert (roll, pitch, rotation) == (0, 0, 0)
        center = np.array([x + a*cosine - b*sine, y + a*sine + b*cosine, z+c])
        sx, sy, sz = map(float, item.findtext('geometry/box/size').split())
        half = np.array([sx*abs(cosine)+sy*abs(sine), sx*abs(sine)+sy*abs(cosine), sz])/2
        yield model.get('name'), center-half, center+half


def ray_hits(origin, point, lower, upper):
    delta = point - origin
    start, end = 0.0, 1.0
    for pos, step, low, high in zip(origin, delta, lower, upper):
        if abs(step) < 1e-9:
            if not low <= pos <= high:
                return False
        else:
            near, far = sorted(((low-pos)/step, (high-pos)/step))
            start, end = max(start, near), min(end, far)
    return start < end


def clearance(points, boxes):
    distances = []
    for _, low, high in boxes:
        outside = np.maximum(np.maximum(low[:2]-points, points-high[:2]), 0)
        distances.append(np.linalg.norm(outside, axis=1))
    return np.min(distances, axis=0)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write-map', action='store_true')
    options = parser.parse_args()
    world = ET.parse(PACKAGE/'worlds/enhanced_residential.sdf')
    phase3 = ET.parse(PACKAGE/'worlds/residential.sdf')
    rover = ".//model[@name='rover']"
    enhanced_rover = world.find(rover)
    phase3_rover = phase3.find(rover)
    for model in (enhanced_rover, phase3_rover):
        chassis = model.find("link[@name='base_link']/visual[@name='visual']")
        chassis.remove(chassis.find('material'))
    normalize = lambda model: ET.canonicalize(ET.tostring(model), strip_text=True)
    assert normalize(enhanced_rover) == normalize(phase3_rover)

    assets = set()
    for uri in world.findall('.//visual/geometry/mesh/uri'):
        path = PACKAGE/'models'/uri.text.removeprefix('model://')
        assets.add(path)
        for image in ET.parse(path).findall('.//{*}library_images/{*}image/{*}init_from'):
            assert (path.parent/image.text).is_file(), (path, image.text)
    assert len(assets) == 11

    boxes = [box for model in world.findall('.//world/model')
             if model.get('name') != 'rover' for box in box_bounds(model)]
    obstacles = [(name, low, high) for name, low, high in boxes
                 if name != 'floor' and high[2] > 0 and low[2] < 0.32]
    waypoints = [(0, 0), (2.15, 0), (2.15, 1.82)]
    points = np.concatenate([np.linspace(a, b, 100) for a, b in zip(waypoints, waypoints[1:])])
    passage = clearance(points, obstacles).min()
    assert passage >= 0.38, passage

    supports = {'floor': 'floor', 'table': 'coffee_table', 'behind': 'floor', 'under_sofa': 'floor'}
    eye = np.array([.18, 0, .40])
    for name, (x, y, z, yaw) in ENHANCED_PRESETS.items():
        # All presets align the case with the world axes.
        hx, hy = (.094, .026) if yaw % 180 == 0 else (.026, .094)
        target_low, target_high = np.array([x-hx, y-hy, z]), np.array([x+hx, y+hy, z+.028])
        support = False
        for model, low, high in boxes:
            if (model == supports[name] and abs(high[2]-z) < 0.0005
                    and np.all(target_low[:2] >= low[:2]) and np.all(target_high[:2] <= high[:2])):
                support = True
            assert not (np.all(target_low < high - 0.0005)
                        and np.all(target_high > low + 0.0005)), (name, model)
        assert support, name
        if name == 'behind':
            sightline = np.array([x, y+.043, z+.025])
            assert any(model == 'refrigerator' and ray_hits(eye, sightline, low, high)
                       for model, low, high in boxes)
    print(f'11 mesh/texture sets, four supported target placements and {passage:.3f} m minimum route clearance')

    if options.write_map:
        gx, gy = np.meshgrid(ORIGIN[0]+(np.arange(WIDTH)+0.5)*RESOLUTION,
                             ORIGIN[1]+(np.arange(HEIGHT)+0.5)*RESOLUTION)
        grid = np.full(gx.shape, 254, dtype=np.uint8)
        grid[(abs(gx) >= 3.8) | (abs(gy) >= 3.2)] = 0
        for _, low, high in obstacles:
            margin = RESOLUTION/2
            blocked = ((gx >= low[0]-margin) & (gx <= high[0]+margin)
                       & (gy >= low[1]-margin) & (gy <= high[1]+margin))
            grid[blocked] = 0
        (PACKAGE/'maps/enhanced_residential.pgm').write_bytes(
            f'P5\n{WIDTH} {HEIGHT}\n255\n'.encode() + grid[::-1].tobytes())

        # Separate prior for range matching at the sensor's nominal height.
        width,height,resolution = WIDTH*2,HEIGHT*2,RESOLUTION/2
        gx,gy = np.meshgrid(ORIGIN[0]+(np.arange(width)+.5)*resolution,
                            ORIGIN[1]+(np.arange(height)+.5)*resolution)
        lidar = np.full(gx.shape,254,dtype=np.uint8)
        for name,low,high in boxes:
            if name != 'floor' and low[2] <= .30 <= high[2]:
                lidar[(gx >= low[0]) & (gx <= high[0]) & (gy >= low[1]) & (gy <= high[1])] = 0
        (PACKAGE/'maps/enhanced_lidar_slice.pgm').write_bytes(
            f'P5\n{width} {height}\n255\n'.encode() + lidar[::-1].tobytes())



if __name__ == '__main__':
    main()
