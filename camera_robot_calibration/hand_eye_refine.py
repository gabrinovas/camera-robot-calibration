# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Joint refinement of the camera pose X and the board pose Y on the reprojection error.

Every board point of every view counts: the maximum-likelihood estimate when the noise is in the
image points.

Eye to hand: camera_T_board_i = X^-1 A_i Y, with X = base_T_camera and Y = tool_T_board.
Eye in hand: camera_T_board_i = X^-1 A_i^-1 Y, with X = tool_T_camera and Y = base_T_board.
With estimate_scale the board points are multiplied by a free scale s: the size of the printed
board as the views see it (a diagnostic, never applied).
"""

from collections import namedtuple

from camera_robot_calibration import transforms
from camera_robot_calibration.config_loader import setting
from camera_robot_calibration.hand_eye_checks import CalibrationError, validate_transform
from camera_robot_calibration.structure import PIXEL, POSE, XYZ
import cv2
import numpy as np
from scipy.optimize import least_squares

# refined camera pose X, other fixed transform Y, board scale (1 unless estimated), RMS in pixels
# of all the points, RMS of every view and the scipy result (jacobian and residuals)
Refinement = namedtuple('Refinement', 'camera_pose other scale rms_px per_view_rms result')


def board_in_camera(camera_pose, other, robot, eye_in_hand):
    """Return camera_T_board of a view predicted by X, Y and its robot pose A."""
    robot_term = transforms.inverse(robot) if eye_in_hand else robot
    return transforms.inverse(camera_pose) @ robot_term @ other


def view_residuals(view, camera_pose, other, scale, camera_matrix, distortion, eye_in_hand):
    """Return the reprojection residuals (pixels, flattened) of the board points of a view."""
    pose = board_in_camera(camera_pose, other, view.robot_pose, eye_in_hand)
    rvec, _ = cv2.Rodrigues(pose[:XYZ, :XYZ])
    projected, _ = cv2.projectPoints(view.object_points * scale, rvec, pose[:XYZ, XYZ],
                                     camera_matrix, distortion)
    return (projected.reshape(-1, PIXEL) - view.image_points).ravel()


def rms_of(residuals):
    """Return the RMS in pixels of flattened reprojection residuals."""
    points = np.asarray(residuals).reshape(-1, PIXEL)
    return float(np.sqrt(np.mean(np.sum(points ** 2, axis=1))))


def _unpack(parameters, estimate_scale):
    camera_pose = transforms.from_pose_vector(parameters[:POSE])
    other = transforms.from_pose_vector(parameters[POSE:2 * POSE])
    return camera_pose, other, (float(parameters[2 * POSE]) if estimate_scale else 1.0)


def refine(camera_pose, other, views, camera_matrix, distortion, eye_in_hand, estimate_scale):
    """Return the Refinement of X and Y (and of the board scale with estimate_scale)."""
    settings = setting('hand_eye', 'refine')
    start = [transforms.pose_vector(camera_pose), transforms.pose_vector(other)]
    if estimate_scale:
        start.append([1.0])

    def residuals(parameters):
        pose, fixed, scale = _unpack(parameters, estimate_scale)
        return np.concatenate([view_residuals(view, pose, fixed, scale, camera_matrix,
                                              distortion, eye_in_hand) for view in views])

    result = least_squares(residuals, np.concatenate(start), loss=settings['loss'],
                           f_scale=settings['f_scale_px'], max_nfev=settings['max_nfev'],
                           x_scale='jac')
    if not result.success:
        raise CalibrationError(f'[Fail-Fast] The refinement did not converge: {result.message}')
    pose, fixed, scale = _unpack(result.x, estimate_scale)
    validate_transform(pose, 'the refined camera pose')
    validate_transform(fixed, 'the refined board pose')
    per_view = [rms_of(view_residuals(view, pose, fixed, scale, camera_matrix, distortion,
                                      eye_in_hand)) for view in views]
    return Refinement(pose, fixed, scale, rms_of(result.fun), per_view, result)
