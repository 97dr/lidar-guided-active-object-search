"""Visual-only styling for presentation worlds."""
import xml.etree.ElementTree as ET


def material(visual, color, accent=None):
    block = visual.find('material')
    if block is None:
        block = ET.SubElement(visual, 'material')
    for channel, value in [('ambient', color), ('diffuse', color),
                           ('specular', accent or '0.22 0.25 0.29 1')]:
        tag = block.find(channel)
        if tag is None:
            tag = ET.SubElement(block, channel)
        tag.text = value


def box_visual(link, name, pose, size, color):
    visual = ET.SubElement(link, 'visual', name=name)
    ET.SubElement(visual, 'pose').text = pose
    shape = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
    ET.SubElement(shape, 'size').text = size
    material(visual, color)


def style_world(path):
    tree = ET.parse(path)
    world = tree.getroot().find('world')
    scene = ET.SubElement(world, 'scene')
    for key, value in [('ambient', '0.62 0.65 0.71 1'),
                       ('background', '0.10 0.14 0.21 1'), ('grid', 'false')]:
        ET.SubElement(scene, key).text = value
    floor = world.find("./model[@name='floor']/link")
    material(floor.find('visual'), '0.22 0.26 0.33 1')
    for axis in ('x', 'y'):
        for meter in range(-3, 4):
            offset = f'{meter} 0' if axis == 'x' else f'0 {meter}'
            size = '0.012 6.84 0.002' if axis == 'x' else '7.84 0.012 0.002'
            color = '0.37 0.44 0.55 1' if meter else '0.46 0.56 0.67 1'
            box_visual(floor, f'grid_{axis}_{meter + 3}', f'{offset} 0.061 0 0 0', size, color)

    for model in world.findall('model'):
        name = model.attrib['name']
        link = model.find('link')
        if name.endswith('_wall') or name.startswith('obstacle_'):
            size = link.findtext('./visual/geometry/box/size')
            x, y, height = map(float, size.split())
            wall = name.endswith('_wall')
            material(link.find('visual'), '0.35 0.44 0.56 1' if wall else '0.70 0.37 0.11 1')
            box_visual(link, 'top_trim', f'0 0 {height / 2} 0 0 0',
                       f'{x} {y} 0.008', '0.51 0.67 0.78 1' if wall else '0.98 0.68 0.26 1')
        elif name == 'search_target':
            material(link.find('visual'), '0.35 0.85 0.45 1')
        elif name == 'rover':
            material(link.find("./visual[@name='visual']"), '0.10 0.62 0.82 1')
            material(link.find("./visual[@name='lidar_housing']"), '0.10 0.15 0.23 1')
            box_visual(link, 'deck', '-0.025 0 0.075 0 0 0',
                       '0.36 0.29 0.018', '0.14 0.23 0.32 1')
            box_visual(link, 'front_stripe', '0.17 0 0.079 0 0 0',
                       '0.07 0.27 0.021', '0.95 0.76 0.31 1')
            for sign in (-1, 1):
                box_visual(link, f'rail_{sign + 1}', f'-0.025 {sign * 0.13} 0.085 0 0 0',
                           '0.29 0.025 0.018', '0.28 0.83 0.94 1')
    tree.write(path, encoding='utf-8', xml_declaration=True)
