# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Checks of a camera-robot calibration once solved: a valid transform and a constant board pose.

With the camera pose X, the other fixed transform of every view (the board in the tool frame when
the camera is fixed, the board in the base frame when it is on the tool) must be the same: its
spread is how much the views disagree.
"""

from camera_robot_calibration import transforms
from camera_robot_calibration.config_loader import setting
from camera_robot_calibration.structure import XYZ
import numpy as np


class CalibrationError(RuntimeError):
    """A calibration cannot be trusted at all (invalid transform, too little data)."""


def validate_transform(transform, what):
    """Fail unless transform is a finite rigid transform (orthonormal rotation, determinant 1)."""
    tolerance = setting('hand_eye', 'validation')
    transform = np.asarray(transform, dtype=float)
    if not np.all(np.isfinite(transform)):
        raise CalibrationError(f'[Fail-Fast] {what} has values that are not finite')
    rotation = transform[:XYZ, :XYZ]
    if np.abs(rotation.T @ rotation - np.eye(XYZ)).max() > tolerance['orthonormal_tolerance'] \
            or abs(np.linalg.det(rotation) - 1.0) > tolerance['determinant_tolerance']:
        raise CalibrationError(f'[Fail-Fast] The rotation of {what} is not a rotation')
    return transform


def fixed_transforms(camera_pose, robots, boards, eye_in_hand):
    """Return the other fixed transform of every view, given the camera pose X."""
    if eye_in_hand:
        return [robot @ camera_pose @ board for robot, board in zip(robots, boards)]
    return [transforms.inverse(robot) @ camera_pose @ board
            for robot, board in zip(robots, boards)]


def spread(fixed):
    """Return (mean distance in mm, mean angle in degrees) of the transforms to their mean."""
    middle = transforms.mean(fixed)
    distances, angles = zip(*(transforms.difference(item, middle) for item in fixed))
    return float(np.mean(distances) * 1000.0), float(np.mean(angles))


def outliers(per_view, threshold_deg, max_fraction, views):
    """Return the views to drop: the worst median invariants above threshold, a limited number."""
    candidates = sorted((value, view) for view, value in per_view.items() if value > threshold_deg)
    allowed = int(max_fraction * views)
    return sorted(view for _, view in candidates[::-1][:allowed])
