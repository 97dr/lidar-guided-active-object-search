from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from perception_sim.residential_target import PRESETS, generate
from perception_sim.target_detection import ColorMarkerDetector, Detection, back_project


def test_paired_marker_requires_both_colors():
    rgb = np.zeros((40, 60, 3), dtype=np.uint8)
    rgb[18:23, 24:29] = (255, 2, 165)
    rgb[18:23, 45:50] = (2, 224, 255)
    detector = ColorMarkerDetector()
    assert detector.detect(rgb) is None
    rgb[18:23, 29:34] = (2, 224, 255)
    result = detector.detect(rgb)
    assert result is not None
    assert result.confidence == 1
    assert np.count_nonzero(result.mask) == 50


def test_localization_uses_mask_and_rejects_outliers():
    depth = np.full((8, 8), 4.0)
    mask = np.zeros((8, 8), dtype=bool)
    mask[3:5, 3:5] = True
    mask[5, 5] = True
    depth[3:5, 3:5] = 1.0
    depth[3, 3] = np.inf
    detection = Detection((2, 2, 7, 7), 0.9, mask)
    assert np.allclose(back_project(detection, depth, (100, 100, 4, 4)),
                       (.005, .005, 1.0))
    depth[3:5, 3:5] = np.nan
    assert back_project(detection, depth, (100, 100, 4, 4)) is None


def test_scenario_presets_and_unmarked_remote(tmp_path):
    package = Path(__file__).resolve().parents[1]
    world = package / 'worlds' / 'residential.sdf'
    model = package / 'models' / 'television_remote' / 'model.sdf'
    output = tmp_path / 'world.sdf'
    source_rover = ET.parse(world).find(".//model[@name='rover']")
    for name, (x, y, z, _) in PRESETS.items():
        generate(world, model, output, name, '', False)
        tree = ET.parse(output)
        remote = tree.find(".//model[@name='television_remote']")
        assert tuple(map(float, remote.findtext('pose').split()[:3])) == (x, y, z)
        assert not remote.findall(".//visual[@name='marker_magenta']")
        assert ET.tostring(source_rover) == ET.tostring(tree.find(".//model[@name='rover']"))
    generate(world, model, output, 'none', '', True)
    assert ET.parse(output).find(".//model[@name='television_remote']") is None
