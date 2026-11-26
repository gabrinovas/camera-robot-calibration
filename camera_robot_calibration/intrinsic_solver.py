# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Intrinsic calibration of a camera from pictures of a board of any type.

Every picture with enough board points gives its object and image points, and
cv2.calibrateCameraExtended computes the camera matrix and the distortion with the flags of
config/intrinsic.yaml. On boards with markers the corners are then found again with that first
result (more accurate than without a camera matrix) and the camera is calibrated again. Pictures
that reproject worse than max_view_rms_px are dropped and the camera is calibrated once more.
"""

from collections import namedtuple
import os

from camera_robot_calibration import detection, targets
from camera_robot_calibration.config_loader import ConfigError, cv_flags, setting
import cv2
import numpy as np

View = namedtuple('View', 'name object_points image_points')
# RMS in pixels, camera matrix, distortion, image size (width, height), standard deviations of the
# intrinsics (OpenCV order), RMS of every view used {name: px}, views used, refused {name: why}
Solution = namedtuple('Solution', 'rms_px camera_matrix distortion image_size std_intrinsics '
                                  'per_view_rms views refused')


def collect(paths, target, camera_matrix, distortion, say):
    """Return (views, refused {name: why}, image size) of the pictures of an intrinsic dataset."""
    limits = setting('detection', 'intrinsic')
    views, refused, size = [], {}, None
    for path in paths:
        name, image = os.path.basename(path), cv2.imread(path)
        if image is None:
            refused[name] = 'it cannot be read as a picture'
            continue
        if size is None:
            size = (image.shape[1], image.shape[0])
        detection.check_size(image, size)
        found = targets.detect(detection.gray_of(image), target, camera_matrix, distortion)
        why = detection.points_problem(found, target, limits)
        if why:
            refused[name] = why
        else:
            views.append(View(name, found.object_points, found.image_points))
        say(f'{name}: ' + (f'not used, {why}' if why else f'{len(found.object_points)} points'))
    return views, refused, size


def calibrate(views, image_size):
    """Return (RMS, camera matrix, distortion, std of the intrinsics, per-view RMS) of views."""
    settings = setting('intrinsic')
    flags = cv_flags(cv2, settings['flags'], 'intrinsic.flags')
    termination = settings['termination']
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, termination['max_iterations'],
                termination['epsilon'])
    objects = [view.object_points.astype(np.float32) for view in views]
    images = [view.image_points.astype(np.float32) for view in views]
    rms, matrix, distortion, _, _, std_intrinsics, _, per_view = cv2.calibrateCameraExtended(
        objects, images, tuple(image_size), None, None, flags=flags, criteria=criteria)
    return float(rms), matrix, distortion.reshape(-1), std_intrinsics.reshape(-1), \
        per_view.reshape(-1)


def _enough(views, minimum):
    if len(views) < minimum:
        raise ConfigError(f'[Fail-Fast] Only {len(views)} pictures can be used, at least '
                          f'{minimum} are needed')


def solve(paths, target, say):
    """Return the Solution of the pictures; fail when too few of them can be used."""
    minimum = setting('detection', 'intrinsic', 'min_pictures')
    views, refused, size = collect(paths, target, None, None, say)
    _enough(views, minimum)
    rms, matrix, distortion, std, per_view = calibrate(views, size)
    if target.has_markers and setting('intrinsic', 'redetect_with_camera'):
        say(f'First result {rms:.3f} px: the corners are found again with it')
        views, refused, size = collect(paths, target, matrix, distortion, say)
        _enough(views, minimum)
        rms, matrix, distortion, std, per_view = calibrate(views, size)
    limit = setting('intrinsic', 'max_view_rms_px')
    kept = [view for view, error in zip(views, per_view) if error <= limit]
    if len(kept) < len(views) and len(kept) >= minimum:
        for view, error in zip(views, per_view):
            if error > limit:
                refused[view.name] = f'reprojection RMS {error:.2f} px (at most {limit} px)'
                say(f'{view.name}: dropped, reprojection RMS {error:.2f} px')
        views = kept
        rms, matrix, distortion, std, per_view = calibrate(views, size)
    rms_of = {view.name: float(error) for view, error in zip(views, per_view)}
    return Solution(rms, matrix, distortion, size, std, rms_of, views, refused)
