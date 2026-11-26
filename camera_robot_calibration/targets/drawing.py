# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""A detection drawn on a copy of the picture: markers, board points, axes and a line of text."""

from camera_robot_calibration.config_loader import setting
from camera_robot_calibration.targets import aruco_api
import cv2
import numpy as np


def _color(section):
    return tuple(int(value) for value in setting('drawing', section, 'color'))


def draw_detection(image, detection, pose=None, camera_matrix=None, distortion=None):
    """
    Return a copy of a colour picture with the detection drawn on it.

    pose: (rvec, tvec) of the board, drawn as axes when given with the camera matrix.
    """
    drawn = image.copy()
    if detection.markers is not None:
        aruco_api.draw_markers(drawn, detection.markers, detection.marker_ids, _color('markers'))
    points = setting('drawing', 'points')
    if detection.image_points is not None:
        for u, v in np.round(detection.image_points).astype(int):
            cv2.circle(drawn, (int(u), int(v)), points['radius_px'], _color('points'),
                       points['thickness_px'], cv2.LINE_AA)
    if pose is not None and camera_matrix is not None:
        axes = setting('drawing', 'axes')
        cv2.drawFrameAxes(drawn, camera_matrix, distortion, pose[0], pose[1], axes['length_m'],
                          axes['thickness_px'])
    return drawn
