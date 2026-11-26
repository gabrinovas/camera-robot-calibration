# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
ChArUco board: a chessboard with a marker in each white square (OpenCV CharucoBoard).

Board frame (OpenCV's): origin at the bottom-left corner of the board, x along the columns, y up.
The markers name every square, so the orientation is always unique and partial views work.
"""

from camera_robot_calibration.config_loader import ConfigError
from camera_robot_calibration.targets import aruco_api
from camera_robot_calibration.targets.base import (Drawing, found, frame_y_up, positive, refused,
                                                   whole)
import numpy as np

HAS_MARKERS = True
MIN_SQUARES = 2


def build(definition):
    """Return the OpenCV board of a definition; fail if the definition is not valid."""
    whole(definition, ['columns', 'rows'], MIN_SQUARES)
    positive(definition, ['square_length_m', 'marker_length_m'])
    if definition['marker_length_m'] >= definition['square_length_m']:
        raise ConfigError('[Fail-Fast] The markers of a ChArUco board must be smaller than its '
                          f"squares: {definition['marker_length_m']} >= "
                          f"{definition['square_length_m']}")
    return aruco_api.charuco_board(definition)


def unique_orientation(definition):
    """Return whether a view of the board tells its orientation apart: always."""
    return True


def size_m(definition):
    """Return (width, height) of the board in meters."""
    return (definition['columns'] * definition['square_length_m'],
            definition['rows'] * definition['square_length_m'])


def center(definition):
    """Return the centre of the board in its frame."""
    width, height = size_m(definition)
    return np.array([width / 2, height / 2, 0.0])


def detect(gray, board, definition, camera_matrix, distortion):
    """Return the Detection of the board corners in a grey picture."""
    markers, marker_ids = aruco_api.detect_markers(gray, board, camera_matrix, distortion)
    if marker_ids is None:
        return refused('no markers of the board in the picture')
    points, ids = aruco_api.charuco_corners(gray, board, markers, marker_ids, camera_matrix,
                                            distortion)
    if points is None:
        return refused(f'{len(marker_ids)} markers but no corner between them')
    object_points = np.asarray(board.chessboardCorners, dtype=float)[ids]
    return found(object_points, points, ids, markers, marker_ids)


def draw(definition, board, pixels_per_meter, margin_px):
    """Return the Drawing of the board at pixels_per_meter inside a white margin."""
    width, height = size_m(definition)
    square_px = round(definition['square_length_m'] * pixels_per_meter)
    size = (definition['columns'] * square_px + 2 * margin_px,
            definition['rows'] * square_px + 2 * margin_px)
    scale = square_px / definition['square_length_m']
    return Drawing(aruco_api.draw(board, size, margin_px), frame_y_up(scale, margin_px, height))
