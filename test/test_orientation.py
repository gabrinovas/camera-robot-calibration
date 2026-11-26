# Copyright 2026 Gabriel Novas
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

"""
The board frame follows the board when it turns in the picture, for the boards that claim it.

Boards whose orientation is unique give their true pose at 0, 90, 180 and 270 degrees; a
chessboard with an even inner_columns + inner_rows is fooled by a half turn, as the core says.
"""

from camera_robot_calibration import targets, transforms
import cv2
import pytest
from synthetic import BOARDS, CAMERA, CHESSBOARD, CIRCLES, NO_DISTORTION, picture, pose

TURNS = [0.0, 90.0, 180.0, 270.0]


def error_after_turn(definition, roll_deg):
    target = targets.make_target(definition)
    truth = pose(target, 0.6, tilt_x_deg=20.0, tilt_y_deg=10.0, roll_deg=roll_deg)
    gray = cv2.cvtColor(picture(target, truth), cv2.COLOR_BGR2GRAY)
    detection = targets.detect(gray, target, CAMERA, NO_DISTORTION)
    assert detection.why == '', detection.why
    ok, rvec, tvec = cv2.solvePnP(detection.object_points, detection.image_points, CAMERA,
                                  NO_DISTORTION, flags=cv2.SOLVEPNP_IPPE)
    return transforms.difference(transforms.from_rvec(rvec, tvec), truth)


@pytest.mark.parametrize('kind', sorted(BOARDS))
@pytest.mark.parametrize('roll_deg', TURNS)
def test_a_board_with_unique_orientation_follows_every_turn(kind, roll_deg):
    assert targets.make_target(BOARDS[kind]).unique_orientation
    distance, angle = error_after_turn(BOARDS[kind], roll_deg)
    assert distance < 0.001 and angle < 0.2, (kind, roll_deg, distance, angle)


def test_the_core_knows_which_boards_tell_their_orientation_apart():
    even = dict(CHESSBOARD, inner_rows=7)
    symmetric = dict(CIRCLES, pattern='symmetric')
    even_rows = dict(CIRCLES, rows=10)
    assert not any(targets.make_target(item).unique_orientation
                   for item in (even, symmetric, even_rows))


def test_a_half_turn_fools_a_chessboard_with_even_corner_count():
    even = dict(CHESSBOARD, inner_rows=7)
    _, angle = error_after_turn(even, 180.0)
    assert angle > 170.0
