# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Reliability of a refined camera-robot calibration.

How precise the camera pose is, how well the calibration predicts a view it has not used, and the
error to expect on the work plane.
"""

from camera_robot_calibration import transforms
from camera_robot_calibration.config_loader import setting
from camera_robot_calibration.hand_eye_refine import refine, rms_of, view_residuals
from camera_robot_calibration.structure import PIXEL, POSE, XYZ
import cv2
import numpy as np


def covariance(result):
    """Return the covariance of the refined parameters (Gauss-Newton, residual variance)."""
    jacobian, residuals = result.jac, result.fun
    freedom = max(len(residuals) - len(result.x), 1)
    variance = float(residuals @ residuals) / freedom
    return np.linalg.pinv(jacobian.T @ jacobian) * variance


def camera_sigma(parameters_covariance):
    """Return (sigma of the camera position in mm, sigma of its rotation in degrees)."""
    rotation = parameters_covariance[:XYZ, :XYZ]
    position = parameters_covariance[XYZ:POSE, XYZ:POSE]
    return (float(np.sqrt(np.trace(position)) * 1000.0),
            float(np.degrees(np.sqrt(np.trace(rotation)))))


def plane_point(parameters, pixel, camera_matrix, distortion, plane_z):
    """Return the point of the plane z = plane_z (base frame) seen at a pixel by camera pose X."""
    camera_pose = transforms.from_pose_vector(parameters)
    normalized = cv2.undistortPoints(np.array([[pixel]], dtype=float), camera_matrix,
                                     distortion).reshape(PIXEL)
    ray = camera_pose[:XYZ, :XYZ] @ np.array([normalized[0], normalized[1], 1.0])
    origin = camera_pose[:XYZ, XYZ]
    return origin + ray * (plane_z - origin[2]) / ray[2]


def plane_error(camera_pose, parameters_covariance, camera_matrix, distortion, image_size,
                plane_z):
    """Return (mean, max) sigma in mm of the horizontal error on the work plane."""
    settings = setting('hand_eye', 'uncertainty')
    grid, step = settings['plane_grid'], settings['derivative_step']
    parameters = transforms.pose_vector(camera_pose)
    covariance_x = parameters_covariance[:POSE, :POSE]
    sigmas = []
    for u in np.linspace(0.0, image_size[0] - 1, grid['columns']):
        for v in np.linspace(0.0, image_size[1] - 1, grid['rows']):
            jacobian = np.zeros((XYZ, POSE))
            for index in range(POSE):
                delta = np.zeros(POSE)
                delta[index] = step
                ahead = plane_point(parameters + delta, (u, v), camera_matrix, distortion,
                                    plane_z)
                behind = plane_point(parameters - delta, (u, v), camera_matrix, distortion,
                                     plane_z)
                jacobian[:, index] = (ahead - behind) / (2 * step)
            point = jacobian @ covariance_x @ jacobian.T
            sigmas.append(float(np.sqrt(point[0, 0] + point[1, 1]) * 1000.0))
    return float(np.mean(sigmas)), float(np.max(sigmas))


def leave_one_out(views, refined, camera_matrix, distortion, eye_in_hand):
    """Return the reprojection RMS of every view predicted by a calibration made without it."""
    predicted = []
    for index, view in enumerate(views):
        rest = views[:index] + views[index + 1:]
        again = refine(refined.camera_pose, refined.other, rest, camera_matrix, distortion,
                       eye_in_hand, False)
        predicted.append(rms_of(view_residuals(view, again.camera_pose, again.other, 1.0,
                                               camera_matrix, distortion, eye_in_hand)))
    return predicted
