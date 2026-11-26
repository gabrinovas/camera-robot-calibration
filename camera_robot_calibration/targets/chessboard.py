# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Chessboard: inner_columns x inner_rows inner corners (cv2.findChessboardCornersSB).

Board frame: origin at the first inner corner, x along the columns, y along the rows (down in the
drawing, whose top-left square is white: then the first corner OpenCV gives is the origin).
Only views of the whole board are used. Its orientation is unique only when inner_columns +
inner_rows is odd: otherwise a half turn looks the same.
"""

from camera_robot_calibration.config_loader import cv_flags, setting
from camera_robot_calibration.targets.base import (Drawing, found, frame_y_down, grid,
                                                   PIXEL_CENTER, positive, refused, whole)
import cv2
import numpy as np

HAS_MARKERS = False
MIN_INNER = 2


def build(definition):
    """Return the board points of a definition; fail if the definition is not valid."""
    whole(definition, ['inner_columns', 'inner_rows'], MIN_INNER)
    positive(definition, ['square_length_m'])
    return grid(definition['inner_columns'], definition['inner_rows'],
                float(definition['square_length_m']))


def unique_orientation(definition):
    """Return whether a view tells the orientation apart: with odd inner_columns + inner_rows."""
    return (definition['inner_columns'] + definition['inner_rows']) % 2 == 1


def size_m(definition):
    """Return (width, height) of the printed board (all its squares) in meters."""
    return ((definition['inner_columns'] + 1) * definition['square_length_m'],
            (definition['inner_rows'] + 1) * definition['square_length_m'])


def center(definition):
    """Return the centre of the inner corners in the board frame."""
    return np.array([(definition['inner_columns'] - 1) * definition['square_length_m'] / 2,
                     (definition['inner_rows'] - 1) * definition['square_length_m'] / 2, 0.0])


def detect(gray, board, definition, camera_matrix, distortion):
    """Return the Detection of the inner corners in a grey picture (the whole board)."""
    flags = cv_flags(cv2, setting('targets', 'chessboard', 'flags'), 'targets.chessboard.flags')
    pattern = (definition['inner_columns'], definition['inner_rows'])
    ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags=flags)
    if not ok:
        return refused('chessboard not found (it must be seen whole)')
    return found(board, corners)


def draw(definition, board, pixels_per_meter, margin_px):
    """Return the Drawing of the board at pixels_per_meter inside a white margin."""
    square_px = round(definition['square_length_m'] * pixels_per_meter)
    columns, rows = definition['inner_columns'] + 1, definition['inner_rows'] + 1
    image = np.full((rows * square_px + 2 * margin_px, columns * square_px + 2 * margin_px),
                    np.iinfo(np.uint8).max, dtype=np.uint8)
    for row in range(rows):
        for column in range(columns):
            if (row + column) % 2 == 1:
                top, left = margin_px + row * square_px, margin_px + column * square_px
                image[top:top + square_px, left:left + square_px] = 0
    scale = square_px / definition['square_length_m']
    origin = (margin_px + square_px - PIXEL_CENTER, margin_px + square_px - PIXEL_CENTER)
    return Drawing(image, frame_y_down(scale, origin))
