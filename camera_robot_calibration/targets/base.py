# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""What every board type shares: the detection result, point grids and drawing frames."""

from collections import namedtuple

from camera_robot_calibration.config_loader import ConfigError
from camera_robot_calibration.structure import PIXEL, XYZ
import numpy as np

# object_points (N x 3, board frame, meters) and image_points (N x 2, pixels) of the board points
# found; ids of those points (or None); markers and marker_ids found (boards with markers, else
# None); why the picture cannot be used ('' when it can)
Detection = namedtuple('Detection', 'object_points image_points ids markers marker_ids why')
# A board drawn to scale: the grey image and the 3 x 3 matrix that takes a pixel (u, v, 1) of the
# image to the board frame (x, y, 1). Pixel coordinates follow OpenCV: the centre of pixel (row,
# column) is at (column, row), so the edge between two pixels lies half a pixel from both.
Drawing = namedtuple('Drawing', 'image pixel_to_board')
PIXEL_CENTER = 0.5  # from the index of a pixel to the edge before it


def refused(why):
    """Return the Detection of a picture where the board cannot be used, saying why."""
    return Detection(None, None, None, None, None, why)


def found(object_points, image_points, ids=None, markers=None, marker_ids=None):
    """Return the Detection of the board points found, as float64 arrays."""
    return Detection(np.asarray(object_points, dtype=float).reshape(-1, XYZ),
                     np.asarray(image_points, dtype=float).reshape(-1, PIXEL), ids, markers,
                     marker_ids, '')


def positive(definition, fields):
    """Fail unless the fields of a board definition are positive numbers."""
    for field in fields:
        value = definition[field]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or value <= 0:
            raise ConfigError(f"[Fail-Fast] The board field '{field}' must be a positive number, "
                              f'not {value!r}')


def whole(definition, fields, minimum):
    """Fail unless the fields of a board definition are whole numbers of at least minimum."""
    for field in fields:
        value = definition[field]
        if isinstance(value, bool) or not isinstance(value, int) or value < minimum:
            raise ConfigError(f"[Fail-Fast] The board field '{field}' must be a whole number "
                              f'of at least {minimum}, not {value!r}')


def grid(columns, rows, spacing):
    """Return the points of a grid, row after row: (column * spacing, row * spacing, 0)."""
    return np.array([[column * spacing, row * spacing, 0.0]
                     for row in range(rows) for column in range(columns)], dtype=float)


def frame_y_down(pixels_per_meter, origin_px):
    """Return the pixel-to-board matrix of a drawing with y downwards (origin in pixel coords)."""
    return np.array([[1.0 / pixels_per_meter, 0.0, -origin_px[0] / pixels_per_meter],
                     [0.0, 1.0 / pixels_per_meter, -origin_px[1] / pixels_per_meter],
                     [0.0, 0.0, 1.0]])


def frame_y_up(pixels_per_meter, margin_px, height_m):
    """Return the pixel-to-board matrix of a drawing with y upwards, drawn from pixel margin_px."""
    edge = margin_px - PIXEL_CENTER
    return np.array([[1.0 / pixels_per_meter, 0.0, -edge / pixels_per_meter],
                     [0.0, -1.0 / pixels_per_meter, height_m + edge / pixels_per_meter],
                     [0.0, 0.0, 1.0]])
