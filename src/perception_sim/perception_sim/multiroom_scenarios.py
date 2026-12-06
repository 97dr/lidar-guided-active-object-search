"""Simulator and evaluator metadata for the multi-room apartment."""


STARTS = {'default': (-.1, 0., 0.)}
TARGETS = {
    'table': (-1.65, 2.83, .376, 90.),
    'living_floor': (-2.53, 1.81, 0., 90.),
    'under_sofa': (-4.215, 2.74, 0., 90.),
    'bedside': (-2.05, -3.55, .37, 90.),
    'bedroom_floor': (-2.1, -2.73, 0., 0.),
    'kitchen_floor': (1.82, 1.87, .008, 90.),
    'dining': (2.33, -2.52, 0., 90.),
    'dining_occluded': (3.62, -2.55, 0., 0.),
}


TARGETS_14 = {
    'table': (-4.10, 3.15, .376, 90.),
    'living_floor': (-4.8, 1.85, 0., 90.),
    'under_sofa': (-6.075, 3.64, 0., 90.),
    'bedside': (-3.75, -3.90, .37, 90.),
    'bedroom_floor': (-4.05, -2.55, 0., 0.),
    'kitchen_floor': (4.85, 2.70, .008, 90.),
    'dining': (3.24, -3.55, 0., 90.),
    'dining_occluded': (4.52, -3.22, 0., 0.),
}
