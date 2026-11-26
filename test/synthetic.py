# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Synthetic pictures of a board seen by a known pinhole camera from a known pose."""

from camera_robot_calibration import targets, transforms
import cv2
import numpy as np
from scipy.spatial.transform import Rotation

CAMERA = np.array([[1400.0, 0.0, 960.0], [0.0, 1400.0, 540.0], [0.0, 0.0, 1.0]])
NO_DISTORTION = np.zeros(5)
SIZE = (1920, 1080)
PIXELS_PER_METER = 3000
MARGIN_PX = 60

CHARUCO = {'name': 'test_charuco', 'type': 'charuco', 'columns': 10, 'rows': 14,
           'square_length_m': 0.02, 'marker_length_m': 0.015, 'dictionary': 'DICT_4X4_100'}
GRID = {'type': 'aruco_grid', 'markers_x': 5, 'markers_y': 7, 'marker_length_m': 0.03,
        'marker_separation_m': 0.008, 'dictionary': 'DICT_APRILTAG_36h11', 'first_marker': 0}
CHESSBOARD = {'type': 'chessboard', 'inner_columns': 9, 'inner_rows': 6, 'square_length_m': 0.025}
CIRCLES = {'type': 'circles', 'pattern': 'asymmetric', 'columns': 4, 'rows': 11,
           'spacing_m': 0.02}
BOARDS = {'charuco': CHARUCO, 'aruco_grid': GRID, 'chessboard': CHESSBOARD, 'circles': CIRCLES}


def frontal_rotation(target):
    """Return the rotation of the board facing the camera, upright in the picture."""
    drawing = targets.draw(target, PIXELS_PER_METER, MARGIN_PX)
    y_down = drawing.pixel_to_board[1, 1] > 0
    return np.eye(3) if y_down else np.diag([1.0, -1.0, -1.0])


def pose(target, distance_m, tilt_x_deg=0.0, tilt_y_deg=0.0, roll_deg=0.0, shift=(0.0, 0.0)):
    """Return camera_T_board: the board centre at distance_m (shifted), tilted and rolled."""
    turn = Rotation.from_euler('xyz', [tilt_x_deg, tilt_y_deg, 0.0], degrees=True).as_matrix()
    roll = Rotation.from_euler('z', roll_deg, degrees=True).as_matrix()
    rotation = turn @ roll @ frontal_rotation(target)
    centre = np.array([shift[0], shift[1], distance_m])
    return transforms.matrix(rotation, centre - rotation @ targets.center(target))


def picture(target, camera_T_board, camera=CAMERA, size=SIZE):
    """Return the colour picture of the board seen from camera_T_board (white background)."""
    drawing = targets.draw(target, PIXELS_PER_METER, MARGIN_PX)
    rotation, translation = camera_T_board[:3, :3], camera_T_board[:3, 3]
    board_to_image = camera @ np.column_stack([rotation[:, 0], rotation[:, 1], translation])
    gray = cv2.warpPerspective(drawing.image, board_to_image @ drawing.pixel_to_board, size,
                               flags=cv2.INTER_LINEAR, borderValue=255)
    return cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)


def project(points, camera_T_board, camera=CAMERA):
    """Return the pixels (N x 2) of board points seen from camera_T_board."""
    rvec, _ = cv2.Rodrigues(camera_T_board[:3, :3])
    pixels, _ = cv2.projectPoints(np.asarray(points, dtype=float), rvec, camera_T_board[:3, 3],
                                  camera, NO_DISTORTION)
    return pixels.reshape(-1, 2)
