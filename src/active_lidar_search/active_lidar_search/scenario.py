"""Simulator-only world generation. Search code never imports this module."""
import json
from pathlib import Path
import random
import xml.etree.ElementTree as ET


LAYOUTS = {
    'occluded': [(1.15, 0.0, 0.36, 0.84)],
    'open': [],
    'presentation': [(1.15, 0.0, 0.36, 0.84), (2.05, 0.18, 0.52, 1.12),
                     (-1.30, 1.60, 0.70, 0.95), (-1.70, -1.25, 0.60, 1.15),
                     (2.45, 1.80, 0.75, 0.58), (1.90, -1.38, 0.45, 0.62)],
    'cluttered': [(1.15, 0.0, 0.36, 0.84), (-1.45, -1.45, 0.7, 1.1),
                  (2.55, -1.65, 0.7, 0.55)],
}
POSITIONS = [(2.00, 0.0), (2.10, 0.35), (2.10, -0.35), (-1.85, 1.10)]


def shape(world, name, x, y, tag, dimensions, height, color):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = f'{x} {y} {height / 2} 0 0 0'
    link = ET.SubElement(model, 'link', name='body')
    for kind in ('collision', 'visual'):
        item = ET.SubElement(link, kind, name=kind)
        geom = ET.SubElement(ET.SubElement(item, 'geometry'), tag)
        for key, value in dimensions.items():
            ET.SubElement(geom, key).text = str(value)
    material = ET.SubElement(item, 'material')
    ET.SubElement(material, 'ambient').text = color
    ET.SubElement(material, 'diffuse').text = color


def generate(source, destination, layout, target, seed, noise):
    rng = random.Random(seed)
    rectangles = LAYOUTS.get(layout)
    if rectangles is None:
        rectangles = json.loads(Path(layout).read_text())
    rectangles = [tuple(map(float, box)) for box in rectangles]
    for x, y, sx, sy in rectangles:
        if (not 0 < sx < 7.8 or not 0 < sy < 6.8
                or not abs(x) + sx / 2 < 3.9 or not abs(y) + sy / 2 < 3.4
                or (abs(x) < sx / 2 + 0.36 and abs(y) < sy / 2 + 0.36)):
            raise ValueError(f'Obstacle outside arena or too close to the spawn: {(x,y,sx,sy)}')

    def valid(x, y):
        return (abs(x) < 3.75 and abs(y) < 3.25 and x*x + y*y > 0.6**2
                and all(abs(x - bx) > sx / 2 + 0.10 or abs(y - by) > sy / 2 + 0.10
                        for bx, by, sx, sy in rectangles))

    if target == 'random':
        candidates = [(x, y) for x, y in POSITIONS if valid(x, y)]
        if not candidates:
            raise ValueError('No seeded target locations fit this layout; set target:=X,Y')
        x, y = rng.choice(candidates)
    else:
        x, y = map(float, target.split(','))
        if not valid(x, y):
            raise ValueError('Target must be inside the arena and clear of obstacles and spawn')

    tree = ET.parse(source)
    world = tree.getroot().find('world')
    for model in list(world.findall('model')):
        if model.attrib['name'] in ('crate', 'cabinet'):
            world.remove(model)
    sensor = world.find(".//sensor[@name='scan']/lidar")
    sensor.remove(sensor.find('noise'))
    if noise:
        block = ET.SubElement(sensor, 'noise')
        for key, value in [('type', 'gaussian'), ('mean', '0'), ('stddev', str(noise))]:
            ET.SubElement(block, key).text = value
    for index, (bx, by, sx, sy) in enumerate(rectangles):
        shape(world, f'obstacle_{index}', bx, by, 'box', {'size': f'{sx} {sy} 0.75'},
              0.75, '0.66 0.45 0.25 1')
    shape(world, 'search_target', x, y, 'cylinder', {'radius': 0.09, 'length': 0.42},
          0.42, '0.25 0.85 0.53 1')
    tree.write(destination, encoding='utf-8', xml_declaration=True)
