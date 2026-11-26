# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
Pose of the board in a picture: detection, limits, PnP and the quality of the view.

The pose is camera_T_board: IPPE gives the candidate poses of the planar board, the one that
reprojects best is refined with Levenberg-Marquardt in float64. A hand-eye view is refused, with
the reason, when it has too few points or markers, reprojects badly or faces the camera.
"""

from collections import namedtuple

from camera_robot_calibration import targets, transforms
from camera_robot_calibration.config_loader import ConfigError, setting
from camera_robot_calibration.structure import COLOR_IMAGE, PIXEL, XYZ
import cv2
import numpy as np

NORMAL = 2  # column of the board z axis in a rotation matrix

# camera_T_board (4 x 4) with its rvec and tvec, board points used, reprojection RMS in pixels,
# tilt in degrees (board normal against the ray to the board centre), distance to the board
# centre in meters, the Detection and the warnings of the view
BoardPose = namedtuple('BoardPose', 'camera_T_board rvec tvec num_points rms_px tilt_deg '
                                    'distance_m detection warnings')


def check_size(image, image_size):
    """Fail unless a picture has the size (width, height) of the intrinsic calibration."""
    height, width = image.shape[:PIXEL]
    if (width, height) != tuple(image_size):
        raise ConfigError(f'[Fail-Fast] The picture is {width}x{height} but the intrinsic '
                          f'calibration is of {image_size[0]}x{image_size[1]}: they belong to '
                          'different resolutions')


def gray_of(image):
    """Return the grey version of a picture."""
    return cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == COLOR_IMAGE else image


def points_problem(detection, target, limits):
    """Return why a Detection has too little of the board for the limits given ('' if enough)."""
    if detection.why:
        return detection.why
    count = len(detection.object_points)
    if count < limits['min_points']:
        return f"few board points ({count}, at least {limits['min_points']} are needed)"
    markers = targets.markers_found(detection)
    if target.has_markers and markers < limits['min_markers']:
        return f"few markers ({markers}, at least {limits['min_markers']} are needed)"
    return ''


def reprojection_rms(object_points, image_points, rvec, tvec, camera_matrix, distortion):
    """Return the RMS in pixels of the board points reprojected with a pose."""
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, distortion)
    residual = projected.reshape(-1, PIXEL) - image_points
    return float(np.sqrt(np.mean(np.sum(residual ** 2, axis=1))))


def solve(object_points, image_points, camera_matrix, distortion):
    """Return (rvec, tvec, RMS) of the best IPPE pose refined with LM, or None."""
    count, rvecs, tvecs, _ = cv2.solvePnPGeneric(object_points, image_points, camera_matrix,
                                                 distortion, flags=cv2.SOLVEPNP_IPPE)
    if not count:
        return None
    pnp = setting('detection', 'pnp')
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, pnp['max_iterations'],
                pnp['epsilon'])
    best = None
    for rvec, tvec in zip(rvecs, tvecs):
        rvec, tvec = cv2.solvePnPRefineLM(object_points, image_points, camera_matrix, distortion,
                                          np.asarray(rvec, dtype=float),
                                          np.asarray(tvec, dtype=float), criteria)
        error = reprojection_rms(object_points, image_points, rvec, tvec, camera_matrix,
                                 distortion)
        if best is None or error < best[2]:
            best = (rvec, tvec, error)
    return best


def tilt_and_distance(camera_T_board, target):
    """Return (tilt in degrees, distance in meters) of the board centre seen by the camera."""
    centre = transforms.apply(camera_T_board, [targets.center(target)])[0]
    distance = float(np.linalg.norm(centre))
    cosine = abs(float(camera_T_board[:XYZ, NORMAL] @ centre)) / distance
    return float(np.degrees(np.arccos(np.clip(cosine, -1.0, 1.0)))), distance


def board_pose(image, target, camera_matrix, distortion, filters):
    """
    Return (BoardPose, '') of the board in a picture of a hand-eye view, or (None, why not).

    filters: whether the reprojection and tilt limits refuse a view (False: only warn).
    """
    limits = setting('detection', 'hand_eye')
    detection = targets.detect(gray_of(image), target, camera_matrix, distortion)
    why = points_problem(detection, target, limits)
    if why:
        return None, why
    solved = solve(detection.object_points, detection.image_points, camera_matrix, distortion)
    if solved is None:
        return None, 'the pose of the board could not be computed'
    rvec, tvec, error = solved
    camera_T_board = transforms.from_rvec(rvec, tvec)
    tilt, distance = tilt_and_distance(camera_T_board, target)
    problems = []
    if error > limits['max_reprojection_rms_px']:
        problems.append(f"reprojection RMS {error:.2f} px (at most "
                        f"{limits['max_reprojection_rms_px']} px)")
    if tilt < limits['min_tilt_deg']:
        problems.append(f"too frontal: tilt {tilt:.1f} deg (at least {limits['min_tilt_deg']})")
    if problems and filters:
        return None, '; '.join(problems)
    warnings = list(problems)
    if limits['warn_reprojection_rms_px'] < error <= limits['max_reprojection_rms_px']:
        warnings.append(f'reprojection RMS {error:.2f} px')
    return BoardPose(camera_T_board, rvec.reshape(XYZ), tvec.reshape(XYZ),
                     len(detection.object_points), error, tilt, distance, detection,
                     warnings), ''
