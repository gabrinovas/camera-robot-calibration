# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""Every board type is validated, found in a synthetic picture and gives back its true pose."""

from camera_robot_calibration import targets, transforms
from camera_robot_calibration.config_loader import ConfigError
import cv2
import numpy as np
import pytest
from synthetic import BOARDS, CAMERA, CHARUCO, NO_DISTORTION, picture, pose


def solved_pose(detection):
    ok, rvec, tvec = cv2.solvePnP(detection.object_points, detection.image_points, CAMERA,
                                  NO_DISTORTION, flags=cv2.SOLVEPNP_IPPE)
    assert ok
    return transforms.from_rvec(rvec, tvec)


@pytest.mark.parametrize('kind', sorted(BOARDS))
def test_each_board_is_found_and_gives_its_true_pose(kind):
    target = targets.make_target(BOARDS[kind])
    truth = pose(target, 0.55, tilt_x_deg=25.0, tilt_y_deg=-20.0, roll_deg=8.0)
    gray = cv2.cvtColor(picture(target, truth), cv2.COLOR_BGR2GRAY)
    detection = targets.detect(gray, target, CAMERA, NO_DISTORTION)
    assert detection.why == '' and len(detection.object_points) >= 20
    distance, angle = transforms.difference(solved_pose(detection), truth)
    assert distance < 0.001 and angle < 0.2, (kind, distance, angle)


def test_a_charuco_board_seen_in_part_is_still_used():
    target = targets.make_target(CHARUCO)
    truth = pose(target, 0.32, tilt_x_deg=15.0, shift=(0.0, 0.06))
    gray = cv2.cvtColor(picture(target, truth), cv2.COLOR_BGR2GRAY)
    detection = targets.detect(gray, target, CAMERA, NO_DISTORTION)
    whole = (CHARUCO['columns'] - 1) * (CHARUCO['rows'] - 1)
    assert detection.why == '' and 0 < len(detection.ids) < whole
    assert targets.markers_found(detection) > 0


def test_a_picture_without_the_board_says_why():
    target = targets.make_target(CHARUCO)
    blank = np.full((200, 300), 255, dtype=np.uint8)
    detection = targets.detect(blank, target)
    assert detection.object_points is None and 'no markers' in detection.why


@pytest.mark.parametrize('definition, message', [
    ({'columns': 3}, 'with a type'),
    ({'type': 'hexagons'}, 'Unknown board type'),
    ({'type': 'chessboard', 'inner_columns': 9}, 'does not say its'),
    (dict(CHARUCO, marker_length_m=0.03), 'smaller than its squares'),
    (dict(CHARUCO, dictionary='DICT_NOPE'), 'DICT_NOPE'),
    (dict(CHARUCO, columns=1), 'whole number'),
    (dict(BOARDS['circles'], pattern='hexagonal'), 'Unknown circle pattern'),
])
def test_a_wrong_definition_fails_fast_naming_the_problem(definition, message):
    with pytest.raises(ConfigError, match=message):
        targets.make_target(definition)


def test_the_definition_is_kept_whole_with_its_name():
    target = targets.make_target(CHARUCO)
    assert target.name == 'test_charuco' and targets.describe(target) == CHARUCO
