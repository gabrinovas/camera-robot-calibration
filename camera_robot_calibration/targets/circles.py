# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Grid of black circles (cv2.findCirclesGrid), symmetric or asymmetric, as in OpenCV's samples.

Board frame: origin at the first circle, x along the columns, y along the rows (down in the
drawing). Symmetric: circle (column, row) at (column, row) * spacing. Asymmetric: circle at
((2 column + row % 2) * spacing, row * spacing), so spacing is the distance between rows. Only an
asymmetric grid with an odd number of rows tells its orientation apart.
"""

from camera_robot_calibration.config_loader import ConfigError, cv_constant, setting
from camera_robot_calibration.targets.base import (Drawing, found, frame_y_down, grid, positive,
                                                   refused, whole)
import cv2
import numpy as np

HAS_MARKERS = False
MIN_CIRCLES = 2
ASYMMETRIC = 'asymmetric'


def build(definition):
    """Return the circle centres of a definition; fail if the definition is not valid."""
    patterns = setting('targets', 'circles', 'patterns')
    if definition['pattern'] not in patterns:
        raise ConfigError(f"[Fail-Fast] Unknown circle pattern '{definition['pattern']}': "
                          f'the core knows {sorted(patterns)}')
    whole(definition, ['columns', 'rows'], MIN_CIRCLES)
    positive(definition, ['spacing_m'])
    spacing = float(definition['spacing_m'])
    columns, rows = definition['columns'], definition['rows']
    if definition['pattern'] != ASYMMETRIC:
        return grid(columns, rows, spacing)
    return np.array([[(2 * column + row % 2) * spacing, row * spacing, 0.0]
                     for row in range(rows) for column in range(columns)], dtype=float)


def unique_orientation(definition):
    """Return whether a view tells the orientation apart: asymmetric with odd rows."""
    return definition['pattern'] == ASYMMETRIC and definition['rows'] % 2 == 1


def size_m(definition):
    """Return (width, height) of the drawn grid, circles included, in meters."""
    points = build(definition)
    diameter = 2 * setting('targets', 'circles', 'radius_fraction') * definition['spacing_m']
    return float(points[:, 0].max()) + diameter, float(points[:, 1].max()) + diameter


def center(definition):
    """Return the centre of the circle centres in the board frame."""
    points = build(definition)
    return (points.min(axis=0) + points.max(axis=0)) / 2


def detect(gray, board, definition, camera_matrix, distortion):
    """Return the Detection of the circle centres in a grey picture (the whole grid)."""
    settings = setting('targets', 'circles')
    flags = cv_constant(cv2, settings['patterns'][definition['pattern']], 'targets.circles')
    parameters = cv2.SimpleBlobDetector_Params()
    for field, value in settings['blob_detector'].items():
        setattr(parameters, field, value)
    ok, centres = cv2.findCirclesGrid(gray, (definition['columns'], definition['rows']),
                                      flags=flags,
                                      blobDetector=cv2.SimpleBlobDetector_create(parameters))
    if not ok:
        return refused('grid of circles not found (it must be seen whole)')
    return found(board, centres)


def draw(definition, board, pixels_per_meter, margin_px):
    """Return the Drawing of the grid at pixels_per_meter inside a white margin."""
    radius_m = setting('targets', 'circles', 'radius_fraction') * definition['spacing_m']
    width, height = size_m(definition)
    image = np.full((round(height * pixels_per_meter) + 2 * margin_px,
                     round(width * pixels_per_meter) + 2 * margin_px), np.iinfo(np.uint8).max,
                    dtype=np.uint8)
    origin = (margin_px + radius_m * pixels_per_meter, margin_px + radius_m * pixels_per_meter)
    bits = setting('targets', 'circles', 'subpixel_bits')
    unit = float(1 << bits)  # cv2.circle takes fixed-point coordinates with that many bits
    for x, y, _ in board:
        centre = (round((origin[0] + x * pixels_per_meter) * unit),
                  round((origin[1] + y * pixels_per_meter) * unit))
        cv2.circle(image, centre, round(radius_m * pixels_per_meter * unit), 0, cv2.FILLED,
                   cv2.LINE_AA, bits)
    return Drawing(image, frame_y_down(pixels_per_meter, origin))
