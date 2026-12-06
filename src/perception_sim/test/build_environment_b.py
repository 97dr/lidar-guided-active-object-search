"""Generate the canonical multi-room SDF and both occupancy projections."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from audit_enhanced_layout import PACKAGE, box_bounds


def element(parent, tag, value):
    ET.SubElement(parent, tag).text = value


def values(items):
    return ' '.join(f'{x:.8g}' for x in items)


def model(world, name):
    item = ET.SubElement(world, 'model', name=name)
    element(item, 'static', 'true')
    element(item, 'pose', '0 0 0 0 0 0')
    return ET.SubElement(item, 'link', name='body')


def box(link, name, center, size, color, *, collision=True):
    for kind in ('collision', 'visual') if collision else ('visual',):
        item = ET.SubElement(link, kind, name=name)
        element(item, 'pose', values((*center, 0, 0, 0)))
        element(ET.SubElement(ET.SubElement(item, 'geometry'), 'box'), 'size', values(size))
        if kind == 'visual':
            material = ET.SubElement(item, 'material')
            for tag in ('ambient', 'diffuse'):
                element(material, tag, color)


def wall(link, name, axis, fixed, lo, hi, color, *, bottom=0., top=2.4, thickness=.16):
    center = ((lo + hi) / 2, fixed, (bottom + top) / 2)
    size = (hi - lo, thickness, top - bottom)
    if axis == 'y':
        center = (center[1], center[0], center[2])
        size = (size[1], size[0], size[2])
    box(link, name, center, size, color)


def partition(link, name, axis, fixed, lo, hi, openings, color, **dimensions):
    previous = lo
    for index, (start, end) in enumerate(openings):
        wall(link, f'{name}_{index}', axis, fixed, previous, start, color, **dimensions)
        wall(link, f'{name}_lintel_{index}', axis, fixed, start, end, color, bottom=2.10, **dimensions)
        previous = end
    wall(link, f'{name}_end', axis, fixed, previous, hi, color, **dimensions)


def build_world(destination):
    tree = ET.parse(PACKAGE / 'worlds/enhanced_residential.sdf')
    world = tree.getroot().find('world')
    materials = {'wall': '.85 .83 .76 1', 'hall': '.74 .77 .70 1'}
    positions = {
        'sofa': (-3.94, 2.60),
        'coffee_table': (-1.65, 2.83),
        'tv_stand': (-1.22, 3.60),
        'television': (-1.22, 3.63),
        'kitchen': (3.44, 2.96),
        'breakfast_bar': (3.75, 1.95),
        'refrigerator': (4.43, 1.56),
        'dining_table': (3.60, -2.48),
        'chair_north_1': (3.19, -1.78),
        'chair_north_2': (4.02, -1.78),
        'chair_south_1': (3.19, -3.18),
        'chair_south_2': (4.02, -3.18),
    }
    for item in list(world.findall('model')):
        name = item.get('name')
        if name in positions:
            pose = item.find('pose')
            pose.text = values((*positions[name], *map(float, pose.text.split()[2:])))
        elif name == 'rover':
            item.find('pose').text = '-0.1 0 .14 0 0 0'
        else:
            world.remove(item)

    floor = model(world, 'floor')
    box(floor, 'slab', (0, 0, -.06), (10.24, 8.24, .12), '.66 .49 .35 1')
    box(floor, 'kitchen_tile', (2.50, 2.50, .004), (4.84, 2.80, .008), '.64 .67 .65 1')
    box(floor, 'bedroom_rug', (-3.78, -2.82, .0025), (2.22, 1.93, .005), '.39 .44 .46 1')
    for i in range(22):
        x = -4.9 + .45 * i
        box(floor, f'hall_grain_{i}', (x, 0, .0003), (.004, 1.78, .0004),
            '.50 .36 .25 1', collision=False)

    structure = model(world, 'partitions')
    for label, axis, fixed, lo, hi in (
        ('south', 'x', -4.08, -5.16, 5.16), ('north', 'x', 4.08, -5.16, 5.16),
        ('west', 'y', -5.08, -4., 4.), ('east', 'y', 5.08, -4., 4.),
    ):
        wall(structure, label, axis, fixed, lo, hi, materials['wall'])
    partition(structure, 'north_hall', 'x', .95, -5., 5.,
              ((-3.15, -1.65), (.95, 2.45)), materials['hall'])
    partition(structure, 'south_hall', 'x', -.95, -5., 5.,
              ((-2.05, -.55), (1.15, 2.65)), materials['hall'])
    partition(structure, 'north_cross', 'y', 0., 1.03, 4., ((1.30, 2.77),), materials['wall'])
    partition(structure, 'south_cross', 'y', 0., -4., -1.03, ((-3.05, -1.60),), materials['wall'])

    bed = model(world, 'bed')
    box(bed, 'frame', (-3.68, -2.86, .15), (2.03, 1.48, .30), '.26 .20 .15 1')
    box(bed, 'mattress', (-3.68, -2.86, .37), (1.99, 1.44, .14), '.84 .83 .78 1')
    box(bed, 'duvet', (-3.51, -2.86, .47), (1.60, 1.40, .06), '.23 .40 .51 1')
    box(bed, 'headboard', (-4.70, -2.86, .48), (.09, 1.52, .96), '.32 .24 .18 1')
    for y in (-3.22, -2.50):
        box(bed, f'pillow_{y}', (-4.36, y, .47), (.4, .56, .08), '.92 .89 .82 1')
    side = model(world, 'bedside')
    box(side, 'cabinet', (-2.05, -3.55, .16), (.52, .47, .32), '.47 .33 .22 1')
    box(side, 'top', (-2.05, -3.55, .345), (.58, .53, .05), '.61 .46 .31 1')

    ET.indent(tree, space='  ')
    tree.write(destination, encoding='utf-8', xml_declaration=True)
    return world


def maps(world, destination, *, half=(5., 4.), prefix='multiroom'):
    boxes = [item for shape in world.findall('model') if shape.get('name') not in ('floor', 'rover')
             for item in box_bounds(shape)]
    for stem, resolution, lidar in [(f'{prefix}_collision', .05, False),
                                     (f'{prefix}_lidar_slice', .025, True)]:
        origin = tuple(-size - .2 for size in half)
        width, height = (round(-2 * edge / resolution) for edge in origin)
        gx, gy = np.meshgrid(origin[0] + (np.arange(width)+.5)*resolution,
                             origin[1] + (np.arange(height)+.5)*resolution)
        picture = np.full(gx.shape, 254, dtype=np.uint8)
        if not lidar:
            picture[(abs(gx) >= half[0]) | (abs(gy) >= half[1])] = 0
        for _, low, high in boxes:
            intersects = low[2] <= .30 <= high[2] if lidar else high[2] > 0 and low[2] < .32
            if intersects:
                margin = 0 if lidar else resolution / 2
                picture[(gx >= low[0]-margin) & (gx <= high[0]+margin)
                        & (gy >= low[1]-margin) & (gy <= high[1]+margin)] = 0
        (destination / (stem + '.pgm')).write_bytes(
            f'P5\n{width} {height}\n255\n'.encode() + picture[::-1].tobytes())
        (destination / (stem + '.yaml')).write_text(
            f'image: {stem}.pgm\nmode: trinary\nresolution: {resolution}\n'
            f'origin: [{origin[0]}, {origin[1]}, 0.0]\n'
            'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=PACKAGE)
    args = parser.parse_args()
    maps(build_world(args.root / 'worlds/multiroom_residential.sdf'), args.root / 'maps')


if __name__ == '__main__':
    main()
