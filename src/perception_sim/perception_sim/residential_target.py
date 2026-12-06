"""Scenario-only target placement. The observation process never imports this module."""
import math
import xml.etree.ElementTree as ET


PRESETS = {
    'floor': (0.95, 0.0, 0.0, 90.0),
    'table': (-1.95, 1.55, 0.42, 90.0),
    'behind': (0.93, 2.0, 0.0, 90.0),
    'under_sofa': (-3.10, 1.55, 0.0, 90.0),
}


ENHANCED_PRESETS = {
    'floor': (0.95, 0.0, 0.0, 90),
    'table': (-1.58, 1.29, 0.376, 90),
    'behind': (3.51, 0.67, 0.008, 90),
    'under_sofa': (-3.035, 1.83, 0.005, 90),
}
def pose(placement, yaw, presets=PRESETS, *, bounds=(3.69, 3.09)):
    if placement in presets:
        x, y, z, heading = presets[placement]
    else:
        x, y, z, heading = map(float, placement.split(','))
    if yaw:
        heading = float(yaw)
    if not (all(map(math.isfinite, (x, y, z, heading)))
            and abs(x) < bounds[0] and abs(y) < bounds[1] and 0 <= z < 1.5):
        raise ValueError('Target must have a finite pose inside the residential world')
    return x, y, z, 0.0, 0.0, math.radians(heading)


def generate(world, model, destination, placement, yaw, marked, *, presets=PRESETS, rover_pose=None, bounds=(3.69, 3.09)):
    tree = ET.parse(world)
    scene = tree.getroot().find('world')
    if rover_pose is not None:
        scene.find("model[@name='rover']/pose").text = rover_pose
    if placement != 'none':
        remote = ET.parse(model).getroot().find('model')
        ET.SubElement(remote, 'pose').text = ' '.join(map(str, pose(placement, yaw, presets, bounds=bounds)))
        if not marked:
            body = remote.find('link')
            for visual in list(body.findall('visual')):
                if visual.get('name').startswith('marker_'):
                    body.remove(visual)
        scene.append(remote)
    tree.write(destination, encoding='utf-8', xml_declaration=True)
