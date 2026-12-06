"""Generate the 14 by 10 m revision with original-scale furniture."""
import xml.etree.ElementTree as ET

from build_environment_b import PACKAGE, box, maps, model, partition, values, wall


def build(destination):
    tree = ET.parse(PACKAGE / 'worlds/multiroom_residential.sdf')
    world = tree.getroot().find('world')
    positions = {
        'sofa': (-5.8, 3.50), 'coffee_table': (-4.10, 3.15),
        'tv_stand': (-2.05, 4.68), 'television': (-2.05, 4.71),
        'kitchen': (5.14, 3.92), 'breakfast_bar': (4.45, 1.93), 'refrigerator': (6.40, 1.74),
        'dining_table': (4.50, -3.15), 'chair_north_1': (4.09, -2.45),
        'chair_north_2': (4.92, -2.45), 'chair_south_1': (4.09, -3.85),
        'chair_south_2': (4.92, -3.85),
    }
    for item in list(world.findall('model')):
        name = item.get('name')
        if name in positions:
            pose = item.find('pose')
            pose.text = values((*positions[name], *map(float, pose.text.split()[2:])))
        elif name in ('bed', 'bedside'):
            delta = (-1.66, -.39) if name == 'bed' else (-1.70, -.35)
            item.find('pose').text = values((*delta, 0, 0, 0, 0))
        elif name in ('floor', 'partitions'):
            world.remove(item)

    floor = model(world, 'floor')
    box(floor, 'slab', (0, 0, -.06), (14.24, 10.24, .12), '.66 .49 .35 1')
    box(floor, 'living_rug', (-4.55, 3.16, .0025), (2.35, 2.10, .005), '.42 .49 .46 1')
    box(floor, 'kitchen_tile', (3.50, 3., .004), (6.84, 3.84, .008), '.64 .67 .65 1')

    structure = model(world, 'partitions')
    wall_color, hall_color = '.85 .83 .76 1', '.74 .77 .70 1'
    dims = dict(top=2.50, thickness=.15)
    for label, axis, fixed, lo, hi in (
        ('south', 'x', -5.075, -7.15, 7.15), ('north', 'x', 5.075, -7.15, 7.15),
        ('west', 'y', -7.075, -5., 5.), ('east', 'y', 7.075, -5., 5.),
    ):
        wall(structure, label, axis, fixed, lo, hi, wall_color, **dims)
    partition(structure, 'north_hall', 'x', .925, -7., 7.,
              ((-4.10, -2.90), (2.90, 4.10)), hall_color, **dims)
    partition(structure, 'south_hall', 'x', -.925, -7., 7.,
              ((-5.30, -4.10), (4.10, 5.30)), hall_color, **dims)
    partition(structure, 'north_cross', 'y', 0., 1., 5., ((2.0, 3.2),), wall_color, **dims)
    partition(structure, 'south_cross', 'y', 0., -5., -1., ((-3.2, -2.0),), wall_color, **dims)

    wardrobe = model(world, 'wardrobe')
    box(wardrobe, 'frame', (-1.8, -4.67, 1.05), (1.74, .62, 2.10), '.49 .34 .23 1')
    for x in (-2.23, -1.37):
        box(wardrobe, f'door_{x}', (x, -4.35, 1.05), (.85, .025, 2.04), '.61 .45 .30 1')
        box(wardrobe, f'pull_{x}', (x, -4.33, 1.02), (.025, .021, .18),
            '.20 .19 .18 1', collision=False)
    ET.indent(tree, space='  ')
    tree.write(destination, encoding='utf-8', xml_declaration=True)
    return world


if __name__ == '__main__':
    maps(build(PACKAGE / 'worlds/multiroom14_residential.sdf'), PACKAGE / 'maps',
         half=(7., 5.), prefix='multiroom14')
