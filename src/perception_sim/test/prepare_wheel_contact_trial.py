"""Create a temporary diagnostic world with a different tread collision width."""
import argparse
from pathlib import Path
import xml.etree.ElementTree as ET


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('destination',type=Path)
    parser.add_argument('--width',type=float,default=.01)
    options = parser.parse_args()
    if not 0 < options.width <= .05 or options.destination.exists():
        parser.error('Choose a new output path and a collision width in (0, 0.05] m')
    package = Path(__file__).resolve().parents[1]
    tree = ET.parse(package/'worlds/enhanced_residential.sdf')
    rover = tree.find(".//model[@name='rover']")
    for side in ('left','right'):
        length = rover.find(f"link[@name='{side}_wheel']/collision/geometry/cylinder/length")
        length.text = str(options.width)
    tree.write(options.destination,encoding='utf-8',xml_declaration=True)


if __name__ == '__main__':
    main()
