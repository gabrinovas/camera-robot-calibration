# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
The ArUco functions of OpenCV, all in this module.

The core uses the ArUco API of OpenCV up to version 4.6 (ROS 2 Humble has 4.5.4); OpenCV 4.7
replaced it. Supporting a newer OpenCV means changing this module only.
"""

from camera_robot_calibration.config_loader import ConfigError, cv_constant, setting
import cv2
import numpy as np

FUNCTIONS = ('Dictionary_get', 'DetectorParameters_create', 'detectMarkers',
             'refineDetectedMarkers', 'interpolateCornersCharuco', 'CharucoBoard_create',
             'GridBoard_create', 'getBoardObjectAndImagePoints', 'drawDetectedMarkers')
BORDER_BITS = 1  # black border of a marker, in bits: the one of the predefined dictionaries


def _aruco():
    aruco = getattr(cv2, 'aruco', None)  # runtime-default: an OpenCV without the contrib modules
    missing = [name for name in FUNCTIONS if aruco is None or not hasattr(aruco, name)]
    if missing:
        raise ConfigError(f'[Fail-Fast] This OpenCV ({cv2.__version__}) has no '
                          f'cv2.aruco.{missing[0]}: the core needs the ArUco API of '
                          'OpenCV 4.6 or older')
    return aruco


def dictionary(name):
    """Return the predefined dictionary called name (DICT_4X4_100, DICT_APRILTAG_36h11...)."""
    aruco = _aruco()
    if not str(name).startswith('DICT_'):
        raise ConfigError(f"[Fail-Fast] '{name}' is not a predefined dictionary of cv2.aruco")
    return aruco.Dictionary_get(cv_constant(aruco, name, 'dictionary of the board'))


def charuco_board(definition):
    """Return the OpenCV ChArUco board of a definition."""
    return _aruco().CharucoBoard_create(
        definition['columns'], definition['rows'], float(definition['square_length_m']),
        float(definition['marker_length_m']), dictionary(definition['dictionary']))


def grid_board(definition):
    """Return the OpenCV grid of markers of a definition."""
    return _aruco().GridBoard_create(
        definition['markers_x'], definition['markers_y'], float(definition['marker_length_m']),
        float(definition['marker_separation_m']), dictionary(definition['dictionary']),
        definition['first_marker'])


def detect_markers(gray, board, camera_matrix, distortion):
    """Return (marker corners, marker ids or None) of a board in a grey picture."""
    aruco, settings = _aruco(), setting('targets', 'markers')
    parameters = aruco.DetectorParameters_create()
    parameters.cornerRefinementMethod = cv_constant(
        aruco, settings['corner_refinement'], 'targets.markers.corner_refinement')
    corners, ids, rejected = aruco.detectMarkers(gray, board.dictionary, parameters=parameters)
    if settings['refine_detected'] and ids is not None:
        corners, ids, _, _ = aruco.refineDetectedMarkers(
            gray, board, corners, ids, rejected, cameraMatrix=camera_matrix,
            distCoeffs=distortion, parameters=parameters)
    return corners, ids


def charuco_corners(gray, board, corners, ids, camera_matrix, distortion):
    """Return (corner points N x 2, corner ids) interpolated from the markers, or (None, None)."""
    count, points, point_ids = _aruco().interpolateCornersCharuco(
        corners, ids, gray, board, cameraMatrix=camera_matrix, distCoeffs=distortion,
        minMarkers=setting('targets', 'markers', 'interpolation_min_markers'))
    if not count:
        return None, None
    return np.asarray(points, dtype=float).reshape(-1, 2), np.asarray(point_ids).reshape(-1)


def board_points(board, corners, ids):
    """Return (object points, image points) of the corners of the markers found on a board."""
    object_points, image_points = _aruco().getBoardObjectAndImagePoints(board, corners, ids)
    return object_points, image_points


def draw(board, size_px, margin_px):
    """Return the grey image of a board drawn to fill size_px (width, height) inside the margin."""
    return board.draw(tuple(int(value) for value in size_px), marginSize=int(margin_px),
                      borderBits=BORDER_BITS)


def draw_markers(image, corners, ids, color):
    """Draw the markers found on a colour image."""
    _aruco().drawDetectedMarkers(image, corners, ids, tuple(int(value) for value in color))
