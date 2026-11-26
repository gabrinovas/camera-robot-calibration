# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Calibration boards: a board definition, validated, and the board found in a picture.

A definition is a dict {type, <fields of the type>} with an optional name; the fields of each type
are in config/targets.yaml. A new type is one module of this package (build, unique_orientation,
size_m, center, detect, draw) plus its entry in TYPES and in config/targets.yaml.
"""

from collections import namedtuple

from camera_robot_calibration.config_loader import ConfigError, setting
from camera_robot_calibration.targets import aruco_grid, charuco, chessboard, circles
from camera_robot_calibration.targets.base import Detection, Drawing  # noqa: F401

TYPES = {'charuco': charuco, 'chessboard': chessboard, 'aruco_grid': aruco_grid,
         'circles': circles}
NAME = 'name'
TYPE = 'type'

# name (or ''), type, the definition as given, what OpenCV needs of it, whether it has markers
# and whether a view of it tells its orientation apart
Target = namedtuple('Target', 'name kind definition board has_markers unique_orientation')


def make_target(definition):
    """Return the Target of a board definition; fail naming what is wrong with it."""
    if not isinstance(definition, dict) or TYPE not in definition:
        raise ConfigError(f'[Fail-Fast] A board definition is a mapping with a type, not '
                          f'{definition!r}')
    kind, fields = definition[TYPE], setting('targets', 'types')
    if kind not in fields or kind not in TYPES:
        raise ConfigError(f"[Fail-Fast] Unknown board type '{kind}': the core knows "
                          f'{sorted(TYPES)}')
    missing = [field for field in fields[kind] if field not in definition]
    if missing:
        raise ConfigError(f"[Fail-Fast] The {kind} board definition does not say its {missing}")
    module = TYPES[kind]
    name = str(definition[NAME]) if NAME in definition else ''
    return Target(name, kind, dict(definition), module.build(definition), module.HAS_MARKERS,
                  module.unique_orientation(definition))


def detect(gray, target, camera_matrix=None, distortion=None):
    """Return the Detection of a board in a grey picture (camera_matrix helps the markers)."""
    return TYPES[target.kind].detect(gray, target.board, target.definition, camera_matrix,
                                     distortion)


def describe(target):
    """Return the full definition of a board, as datasets and results keep it."""
    return dict(target.definition)


def size_m(target):
    """Return (width, height) of the board in meters."""
    return TYPES[target.kind].size_m(target.definition)


def center(target):
    """Return the centre of the board points in the board frame."""
    return TYPES[target.kind].center(target.definition)


def draw(target, pixels_per_meter, margin_px):
    """Return the Drawing of a board to scale (pixels_per_meter) inside a white margin."""
    return TYPES[target.kind].draw(target.definition, target.board, pixels_per_meter, margin_px)


def markers_found(detection):
    """Return how many markers a Detection found (0 for boards without markers)."""
    return 0 if detection.marker_ids is None else len(detection.marker_ids)
