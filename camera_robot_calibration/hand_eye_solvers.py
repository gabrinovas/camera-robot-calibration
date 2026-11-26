# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Closed-form camera-robot calibrations (cv2.calibrateHandEye).

They give where the refinement starts and the contrast of its result. OpenCV solves the camera
on the tool (eye in hand). With the camera fixed (eye to hand) it is given the inverse robot
poses, and then it returns the camera in the base frame.
"""

from camera_robot_calibration import transforms
from camera_robot_calibration.config_loader import ConfigError, cv_constant, setting
from camera_robot_calibration.hand_eye_checks import (CalibrationError, fixed_transforms,
                                                      validate_transform)
from camera_robot_calibration.structure import XYZ
import cv2

PREFIX = 'CALIB_HAND_EYE_'


def closed_form(robots, boards, eye_in_hand, method):
    """Return the camera pose X given by a closed-form method; fail if it is not valid."""
    grips = robots if eye_in_hand else [transforms.inverse(robot) for robot in robots]
    rotation, translation = cv2.calibrateHandEye(
        [grip[:XYZ, :XYZ] for grip in grips], [grip[:XYZ, XYZ] for grip in grips],
        [board[:XYZ, :XYZ] for board in boards], [board[:XYZ, XYZ] for board in boards],
        method=cv_constant(cv2, PREFIX + method, 'hand_eye.solvers'))
    return validate_transform(transforms.matrix(rotation, translation),
                              f'the {method} solution')


def other_fixed(camera_pose, robots, boards, eye_in_hand):
    """Return the mean of the other fixed transform of the views, given the camera pose."""
    return transforms.mean(fixed_transforms(camera_pose, robots, boards, eye_in_hand))


def solutions(robots, boards, eye_in_hand):
    """Return ({method: camera pose}, {method: why it failed}); fail if the initial one fails."""
    settings = setting('hand_eye', 'solvers')
    found, failed = {}, {}
    for method in [settings['initial']] + list(settings['contrast']):
        try:
            found[method] = closed_form(robots, boards, eye_in_hand, method)
        except (CalibrationError, ConfigError, cv2.error) as error:
            failed[method] = str(error)
    if settings['initial'] not in found:
        raise CalibrationError(f"[Fail-Fast] The initial closed form {settings['initial']} "
                               f"failed: {failed[settings['initial']]}")
    return found, failed
