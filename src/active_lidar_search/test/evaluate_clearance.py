"""Evaluate Gazebo pose samples offline. No ROS node imports this script."""
import argparse
import math
from pathlib import Path
import re


ROVER = re.compile(r'pose \{\s*name: "rover"\s+id: \d+\s+position \{([^}]*)}')
COORDINATE = re.compile(r'\b([xy]):\s*([-+0-9.eE]+)')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pose_log', type=Path, help='gz topic -e output for dynamic_pose/info')
    args = parser.parse_args()
    samples = []
    for match in ROVER.finditer(args.pose_log.read_text()):
        values = dict(COORDINATE.findall(match[1]))
        samples.append(tuple(float(values.get(axis, 0.0)) for axis in 'xy'))
    if len(samples) < 2:
        parser.error('expected at least two rover poses')
    # Default scenario geometry: inner walls, central box, and cylindrical target.
    def clearance(x, y):
        return min(3.94 - abs(x), 3.44 - abs(y),
                   math.hypot(max(abs(x - 1.15) - 0.18, 0), max(abs(y) - 0.42, 0)),
                   math.hypot(x - 2.0, y) - 0.09)

    minimum = min(clearance(*position) for position in samples)
    displacement = math.dist(samples[0], samples[-1])
    print(f'{len(samples)} poses, {displacement:.3f} m displacement, '
          f'{minimum:.3f} m minimum rover-center clearance')
    return 0 if minimum >= 0.33 and displacement >= 0.8 else 1


if __name__ == '__main__':
    raise SystemExit(main())
