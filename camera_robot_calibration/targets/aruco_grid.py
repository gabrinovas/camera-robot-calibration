# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Grid of markers (OpenCV GridBoard), with any predefined dictionary, AprilTag ones included.

Board frame (OpenCV's): origin at the bottom-left corner of the grid, x along the columns, y up.
The board points are the four corners of every marker found, so partial views work. A sheet
printed by another tool (a Kalibr AprilGrid, for example) has other ids and is not this board.
"""

from camera_robot_calibration.targets import aruco_api
from camera_robot_calibration.targets.base import (Drawing, found, frame_y_up, positive, refused,
                                                   whole)
import numpy as np

HAS_MARKERS = True
MIN_MARKERS = 1
FIRST_ID = 0


def build(definition):
    """Return the OpenCV board of a definition; fail if the definition is not valid."""
    whole(definition, ['markers_x', 'markers_y'], MIN_MARKERS)
    whole(definition, ['first_marker'], FIRST_ID)
    positive(definition, ['marker_length_m', 'marker_separation_m'])
    return aruco_api.grid_board(definition)


def unique_orientation(definition):
    """Return whether a view of the board tells its orientation apart: always."""
    return True


def size_m(definition):
    """Return (width, height) of the grid of markers in meters."""
    length, gap = definition['marker_length_m'], definition['marker_separation_m']
    return (definition['markers_x'] * length + (definition['markers_x'] - 1) * gap,
            definition['markers_y'] * length + (definition['markers_y'] - 1) * gap)


def center(definition):
    """Return the centre of the grid in its frame."""
    width, height = size_m(definition)
    return np.array([width / 2, height / 2, 0.0])


def detect(gray, board, definition, camera_matrix, distortion):
    """Return the Detection of the corners of the markers in a grey picture."""
    markers, marker_ids = aruco_api.detect_markers(gray, board, camera_matrix, distortion)
    if marker_ids is None:
        return refused('no markers of the board in the picture')
    object_points, image_points = aruco_api.board_points(board, markers, marker_ids)
    if object_points is None or not len(object_points):
        return refused(f'{len(marker_ids)} markers, none of this board')
    return found(object_points, image_points, None, markers, marker_ids)


def draw(definition, board, pixels_per_meter, margin_px):
    """Return the Drawing of the grid at pixels_per_meter inside a white margin."""
    width, height = size_m(definition)
    size = (round(width * pixels_per_meter) + 2 * margin_px,
            round(height * pixels_per_meter) + 2 * margin_px)
    scale = (size[0] - 2 * margin_px) / width
    return Drawing(aruco_api.draw(board, size, margin_px), frame_y_up(scale, margin_px, height))
